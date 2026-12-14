#include "audio_sink.hpp"

#include <toast/log.hpp>

#if defined(_WIN32)
// clang-format off
#include <windows.h>
#include <audioclient.h>
#include <mmdeviceapi.h>
#include <propkeydef.h>
#include <propsys.h>
#include <functiondiscoverykeys_devpkey.h>
// clang-format on
#include <wrl/client.h>

#include <algorithm>
#include <atomic>
#include <cwctype>
#include <thread>
#include <vector>
#endif

namespace dualsense {

#if defined(_WIN32)

namespace {

using Microsoft::WRL::ComPtr;

constexpr REFERENCE_TIME k_buffer_duration = 200000;    // 20 ms in units of 100 ns
constexpr usize k_haptic_channels = 4;

auto lower(std::wstring text) -> std::wstring {
	std::ranges::transform(text, text.begin(), [](wchar_t c) { return static_cast<wchar_t>(std::towlower(c)); });
	return text;
}

auto narrow(const std::wstring& text) -> std::string {
	std::string out;
	for (const wchar_t c : text) {
		out.push_back(c < 128 ? static_cast<char>(c) : '?');
	}
	return out;
}

class WasapiSink final : public IAudioSink {
public:
	explicit WasapiSink(HapticMixer& mixer) : m_mixer(mixer) { }

	~WasapiSink() override {
		close();
	}

	auto open(std::string& reason) -> bool override {
		if (isOpen()) {
			return true;
		}

		// setup runs on the render thread since COM wants its own apartment
		std::atomic<int> state {0};
		m_reason.clear();
		m_stop = false;
		m_thread = std::thread([this, &state] { run(state); });
		while (state.load() == 0) {
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}

		if (state.load() < 0) {
			reason = m_reason;
			m_thread.join();
			return false;
		}
		m_open = true;
		return true;
	}

	void close() override {
		m_stop = true;
		if (m_thread.joinable()) {
			m_thread.join();
		}
		m_open = false;
	}

	[[nodiscard]]
	auto isOpen() const -> bool override {
		return m_open;
	}

private:
	void fail(std::atomic<int>& state, std::string reason) {
		m_reason = std::move(reason);
		state = -1;
	}

	void run(std::atomic<int>& state) {
		const HRESULT com = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
		const bool uninit = SUCCEEDED(com);

		ComPtr<IMMDeviceEnumerator> enumerator;
		if (FAILED(CoCreateInstance(__uuidof(MMDeviceEnumerator), nullptr, CLSCTX_ALL, IID_PPV_ARGS(&enumerator)))) {
			fail(state, "the audio device enumerator is not available");
			if (uninit) {
				CoUninitialize();
			}
			return;
		}

		ComPtr<IMMDevice> device;
		std::string name;
		{
			ComPtr<IMMDeviceCollection> devices;
			UINT count = 0;
			if (SUCCEEDED(enumerator->EnumAudioEndpoints(eRender, DEVICE_STATE_ACTIVE, &devices)) && SUCCEEDED(devices->GetCount(&count))) {
				for (UINT i = 0; i < count && device == nullptr; ++i) {
					ComPtr<IMMDevice> candidate;
					ComPtr<IPropertyStore> props;
					PROPVARIANT value;
					PropVariantInit(&value);
					if (FAILED(devices->Item(i, &candidate)) || FAILED(candidate->OpenPropertyStore(STGM_READ, &props)) ||
					    FAILED(props->GetValue(PKEY_Device_FriendlyName, &value))) {
						PropVariantClear(&value);
						continue;
					}
					const std::wstring friendly = value.vt == VT_LPWSTR && value.pwszVal != nullptr ? lower(value.pwszVal) : L"";
					PropVariantClear(&value);
					if (friendly.find(L"wireless controller") != std::wstring::npos || friendly.find(L"dualsense") != std::wstring::npos) {
						device = candidate;
						name = narrow(friendly);
					}
				}
			}
		}
		if (device == nullptr) {
			fail(state, "no audio endpoint named Wireless Controller or DualSense (is it connected with the USB cable?)");
			if (uninit) {
				CoUninitialize();
			}
			return;
		}

		ComPtr<IAudioClient> client;
		WAVEFORMATEX* format = nullptr;
		if (FAILED(device->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr, &client)) || FAILED(client->GetMixFormat(&format))) {
			fail(state, "the audio endpoint of the controller could not be opened");
			if (uninit) {
				CoUninitialize();
			}
			return;
		}

		const usize channels = format->nChannels;
		bool is_float = format->wFormatTag == WAVE_FORMAT_IEEE_FLOAT;
		if (format->wFormatTag == WAVE_FORMAT_EXTENSIBLE) {
			is_float = reinterpret_cast<const WAVEFORMATEXTENSIBLE*>(format)->SubFormat == KSDATAFORMAT_SUBTYPE_IEEE_FLOAT;
		}
		const u32 rate = format->nSamplesPerSec;

		const auto release_format = [&format] {
			CoTaskMemFree(format);
			format = nullptr;
		};

		if (channels < k_haptic_channels) {
			const std::string message = "the endpoint \"" + name + "\" has " + std::to_string(channels) +
			                            " channels, the haptics are channels 3 and 4: set its format to 4 channels in the Windows sound settings";
			release_format();
			fail(state, message);
			if (uninit) {
				CoUninitialize();
			}
			return;
		}
		if (!is_float || format->wBitsPerSample != 32) {
			release_format();
			fail(state, "the endpoint of the controller does not mix in 32 bit float");
			if (uninit) {
				CoUninitialize();
			}
			return;
		}

		HANDLE event = CreateEventW(nullptr, FALSE, FALSE, nullptr);
		ComPtr<IAudioRenderClient> render;
		UINT32 buffer_frames = 0;
		const bool ok = event != nullptr &&
		                SUCCEEDED(client->Initialize(AUDCLNT_SHAREMODE_SHARED, AUDCLNT_STREAMFLAGS_EVENTCALLBACK, k_buffer_duration, 0, format, nullptr)) &&
		                SUCCEEDED(client->SetEventHandle(event)) && SUCCEEDED(client->GetBufferSize(&buffer_frames)) &&
		                SUCCEEDED(client->GetService(IID_PPV_ARGS(&render)));
		release_format();
		if (!ok) {
			if (event != nullptr) {
				CloseHandle(event);
			}
			fail(state, "the audio endpoint of the controller refused the stream");
			if (uninit) {
				CoUninitialize();
			}
			return;
		}

		m_mixer.setSampleRate(rate);
		if (FAILED(client->Start())) {
			CloseHandle(event);
			fail(state, "the audio stream of the controller did not start");
			if (uninit) {
				CoUninitialize();
			}
			return;
		}
		TOAST_INFO("Dualsense", "audio haptics on \"{}\" ({} channels, {} Hz)", name, channels, rate);
		state = 1;

		std::vector<f32> scratch;
		while (!m_stop) {
			if (WaitForSingleObject(event, 100) != WAIT_OBJECT_0) {
				continue;
			}
			UINT32 padding = 0;
			if (FAILED(client->GetCurrentPadding(&padding)) || padding >= buffer_frames) {
				continue;
			}
			const UINT32 frames = buffer_frames - padding;
			BYTE* data = nullptr;
			if (FAILED(render->GetBuffer(frames, &data))) {
				continue;
			}
			scratch.resize(static_cast<usize>(frames) * channels);
			const bool sound = m_mixer.render(scratch, channels);
			std::copy(scratch.begin(), scratch.end(), reinterpret_cast<f32*>(data));
			render->ReleaseBuffer(frames, sound ? 0 : AUDCLNT_BUFFERFLAGS_SILENT);
		}

		client->Stop();
		render.Reset();
		client.Reset();
		CloseHandle(event);
		if (uninit) {
			CoUninitialize();
		}
	}

	HapticMixer& m_mixer;
	std::thread m_thread;
	std::atomic<bool> m_stop {false};
	bool m_open = false;
	std::string m_reason;
};

}

auto makeAudioSink(HapticMixer& mixer) -> std::unique_ptr<IAudioSink> {
	return std::make_unique<WasapiSink>(mixer);
}

#else

namespace {

class NullSink final : public IAudioSink {
public:
	auto open(std::string& reason) -> bool override {
		reason = "audio haptics are only implemented on Windows";
		return false;
	}

	void close() override { }

	[[nodiscard]]
	auto isOpen() const -> bool override {
		return false;
	}
};

}

auto makeAudioSink(HapticMixer& /*mixer*/) -> std::unique_ptr<IAudioSink> {
	return std::make_unique<NullSink>();
}

#endif

}
