#pragma once

// Hook-side sink for "HiFi player" mode: instead of opening the endpoint in
// the Apple Music process, it feeds a cross-process ring that
// am-exclusive-audiohost.exe drains into WASAPI exclusive or ASIO.
//
// If the host is missing or refuses the request, this sink falls back to the
// in-process sink so playback still works (and reports the state honestly).

#include "AudioSink.h"
#include "SharedAudioRing.h"

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

namespace ammod::audio_v2 {

enum class HostMessageType : std::uint32_t {
    Hello = 1,
    HelloAck = 2,
    Open = 3,
    OpenResult = 4,
    Start = 5,
    StartResult = 6,
    Pause = 7,
    Stop = 8,
    Close = 9,
    Shutdown = 10,
};

// Fixed-size control message. Both sides include this header, so the layout is
// identical; PcmFormat is POD and contains no pointers. Bump kHostProtocol
// whenever the layout changes - the host refuses older/newer peers, and the
// hook falls back to its in-process sinks.
inline constexpr std::uint32_t kHostProtocolVersion = 5;

// v5: both peers must be built from the same source revision. The old v4
// handshake only compared a protocol number, so a freshly built hook could
// silently pair with an online audiohost that lacked the matching EOS path.
// Bump this whenever the wire behaviour changes, not just the struct layout.
inline constexpr std::uint64_t kHostBuildId = 0x4F524930'4E763036ULL; // "ORIONv06"

// v0.3.5: hook-side hint for ring depth, in seconds at the source rate
// (replaces the old fixed 10 s). The audiohost owns the final capacity
// because only it knows the section size that was actually mapped.
inline constexpr std::uint32_t kDefaultRingBufferSeconds = 120u;

// Which engine the audiohost should build: 0 WASAPI, 1 DLNA, 2 ASIO, 3 RAAT.
enum class HostTargetKind : std::uint32_t {
    Wasapi = 0,
    Dlna = 1,
    Asio = 2,
    Raat = 3,
};

struct HostMessage final {
    std::uint32_t type{};
    std::uint32_t protocol{kHostProtocolVersion};
    std::uint32_t targetKind{static_cast<std::uint32_t>(HostTargetKind::Wasapi)};
    std::uint32_t size{sizeof(HostMessage)};
    HRESULT result{S_OK};
    PcmFormat format{};
    std::uint32_t periodFrames{};
    std::uint32_t bufferMs{20};
    std::uint32_t ringFrames{};
    std::uint32_t alignmentRetries{3};
    // DLNA pull policy. Without these the engine would prebuffer only ~300 ms
    // and the renderer would refuse to leave its probe loop.
    std::uint32_t streamBufferMs{0};
    std::uint32_t streamSeconds{0};
    std::uint64_t generation{};
    std::uint64_t buildId{kHostBuildId};
    wchar_t asioClsid[64]{};
    wchar_t asioName[128]{};
    // WASAPI: endpoint id. DLNA: the renderer's UDN. RAAT: deviceId.
    wchar_t endpointId[256]{};
    // DLNA: the renderer's device description URL, the only field DlnaSink
    // really needs - it re-resolves the service URLs itself.
    wchar_t dlnaLocation[512]{};
    // RAAT: endpoint network address (e.g. 192.168.108.4).
    wchar_t raatAddress[128]{};
    // RAAT: firmware / raat version string (e.g. 1.1.41).
    wchar_t raatVersion[64]{};
    // RAAT: control port.
    std::uint32_t raatControlPort{0};
};

inline constexpr wchar_t kHostPipePrefix[] = L"\\\\.\\pipe\\AMEAudioHost_";
inline constexpr wchar_t kHostRingPrefix[] = L"Local\\AMEAudioRing_";
inline constexpr wchar_t kHostDataEventPrefix[] = L"Local\\AMEAudioData_";
inline constexpr wchar_t kHostSpaceEventPrefix[] = L"Local\\AMEAudioSpace_";

inline std::wstring HostObjectName(const wchar_t* prefix, std::uint32_t sessionId) {
    return std::wstring(prefix) + std::to_wstring(sessionId);
}

class RemoteSink final : public IAudioSink {
public:
    RemoteSink() noexcept;
    ~RemoteSink() override;

    RemoteSink(const RemoteSink&) = delete;
    RemoteSink& operator=(const RemoteSink&) = delete;

    AudioSinkKind Kind() const noexcept override { return AudioSinkKind::Remote; }

    HRESULT Open(const AudioSinkOpenParams& params) noexcept override;
    HRESULT Start(IIntegerPcmSource& source) noexcept override;
    void Pause() noexcept override;
    void Stop() noexcept override;
    void Close() noexcept override;

    AudioSinkState State() const noexcept override {
        if (fallback_) return fallback_->State();
        HRESULT hostError = S_OK;
        if (ring_.HostFaulted(generation_, hostError)) {
            return AudioSinkState::Faulted;
        }
        return state_.load(std::memory_order_acquire);
    }
    // When the host is unavailable this sink delegates to the in-process one;
    // the counters must come from whoever is actually feeding the endpoint.
    AudioSinkStats Stats() const noexcept override {
        if (fallback_) return fallback_->Stats();
        AudioSinkStats value = stats_;
        value.kind = AudioSinkKind::Remote;
        value.state = state_.load(std::memory_order_acquire);
        HRESULT hostError = S_OK;
        if (ring_.HostFaulted(generation_, hostError)) {
            value.state = AudioSinkState::Faulted;
            value.lastError = FAILED(hostError) ? hostError : E_UNEXPECTED;
        }
        value.submittedFrames = ring_.ConsumedFrames();
        value.bufferedFrames = ring_.BufferedFrames();
        return value;
    }
    const PcmFormat& Format() const noexcept override {
        return fallback_ ? fallback_->Format() : params_.format;
    }
    std::uint32_t BufferFrames() const noexcept override {
        return fallback_ ? fallback_->BufferFrames() : params_.periodFrames;
    }
    std::size_t BufferedFrames() const noexcept override {
        return fallback_ ? fallback_->BufferedFrames()
                         : static_cast<std::size_t>(ring_.BufferedFrames());
    }

    bool WaitingForSource() const noexcept override {
        return fallback_ ? fallback_->WaitingForSource() : false;
    }
    bool EndOfStreamSubmitted() const noexcept override {
        return fallback_ ? fallback_->EndOfStreamSubmitted()
                         : eosSubmitted_.load(std::memory_order_acquire);
    }
    bool EndOfStreamComplete() const noexcept override {
        if (fallback_) return fallback_->EndOfStreamComplete();
        // No local flag: completion is owned by the host, which alone can see
        // the real sink's device-clock drain. The generation check rejects a
        // stamp from the previous track.
        return ring_.HostEosComplete(generation_);
    }
    void SetResumeBlocked(bool blocked) noexcept override {
        if (fallback_) {
            fallback_->SetResumeBlocked(blocked);
            return;
        }
        resumeBlocked_.store(blocked, std::memory_order_release);
    }
    void NotifyNextTrack() noexcept override {
        if (fallback_) fallback_->NotifyNextTrack();
    }
    void CancelNaturalEndOfStreamDelayForSuccessor() noexcept override {
        if (fallback_) {
            fallback_->CancelNaturalEndOfStreamDelayForSuccessor();
            return;
        }
        ring_.MarkSuccessorPending(generation_);
    }

    bool UsingFallback() const noexcept { return fallback_ != nullptr; }
    std::uint32_t TargetKind() const noexcept { return targetKind_; }

private:
    static DWORD WINAPI PumpThreadThunk(void* context) noexcept;
    DWORD PumpThreadMain() noexcept;

    bool Connect() noexcept;
    bool Send(const HostMessage& message) noexcept;
    bool Receive(HostMessage& message) noexcept;
    bool Request(HostMessage& message) noexcept;
    HRESULT OpenFallback(const AudioSinkOpenParams& params) noexcept;
    void StopPump() noexcept;
    void Disconnect() noexcept;

    AudioSinkOpenParams params_{};
    IIntegerPcmSource* source_{};
    std::unique_ptr<IAudioSink> fallback_;

    HANDLE pipe_{INVALID_HANDLE_VALUE};
    HANDLE ringMapping_{};
    void* ringView_{};
    HANDLE dataEvent_{};
    HANDLE spaceEvent_{};
    HANDLE pumpThread_{};
    HANDLE pumpStopEvent_{};

    SharedRingProducer ring_{};
    std::atomic<bool> running_{};
    std::atomic<bool> stopPump_{};
    std::atomic<bool> resumeBlocked_{};
    std::atomic<bool> eosSubmitted_{};
    std::atomic<AudioSinkState> state_{AudioSinkState::Closed};
    AudioSinkStats stats_{};
    std::uint32_t sessionId_{};
    std::uint32_t targetKind_{static_cast<std::uint32_t>(HostTargetKind::Wasapi)};
    // v5: a monotonic generation per Open() so the host's completion stamp
    // can be matched to exactly one track. Starts at 1 (0 means "no stamp").
    std::uint64_t generation_{SharedRingHeader::kNoGeneration};
};

} // namespace ammod::audio_v2
