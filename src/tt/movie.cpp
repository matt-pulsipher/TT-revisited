#include "tt/movie.h"

#include "base/log.h"
#include "vfs/vfs.h"

#ifdef TT_HAVE_AC3
extern "C" {
#include <libavcodec/avcodec.h>
}
#include <algorithm>
#include <cmath>
#endif

namespace tt {
namespace {
using namespace gt3r;
using video::Movie;

#ifdef TT_HAVE_AC3
// The opening films carry IEC 61937 bursts split across private PES packets.
// Keep the shared player's demuxer, queue, PTS clock and SDL output. Decode
// one Dolby Digital frame at a time to six interleaved channels.
class Dapx final : public Movie::AudioDecoder {
    AVCodecContext* context_ = nullptr;
    AVPacket* packet_ = nullptr;
    AVFrame* frame_ = nullptr;
    Movie::ReadFn read_;
    u32 count_ = 0, index_ = 0;
    static constexpr int channels = 6, samples = 1536, burst = 0xa08;
    int cursor_ = samples;

    void decode() {
        Bytes bytes(burst);
        read_(16 + u64(index_) * burst, bytes.data(), bytes.size());
        if (rd32(bytes,0) != 0x4e1ff872 || (rd16(bytes,4) & 31) != 1 ||
            rd16(bytes,6) != 8 * (burst - 8) || rd16(bytes,8) != 0x0b77)
            throw FormatError("DAPX: invalid AC-3 burst");
        av_packet_unref(packet_);
        if (av_new_packet(packet_, burst - 8) < 0) throw FormatError("DAPX: packet allocation failed");
        for (int i=0; i<packet_->size; ++i) packet_->data[i] = bytes[8 + (i^1)];
        if (avcodec_send_packet(context_,packet_) < 0 || avcodec_receive_frame(context_,frame_) < 0 ||
            frame_->sample_rate != 48000 || frame_->ch_layout.nb_channels != channels ||
            frame_->nb_samples != samples || frame_->format != AV_SAMPLE_FMT_FLTP)
            throw FormatError("DAPX: expected a 48 kHz 5.1 audio frame");
        cursor_ = 0;
        ++index_;
    }

public:
    ~Dapx() override {
        av_frame_free(&frame_);
        av_packet_free(&packet_);
        avcodec_free_context(&context_);
    }

    void open(ByteSpan header,video::MovieInfo& info,Movie::ReadFn read) override {
        if (header.size() < 16 || !has_magic(header,"DAPX") || rd32(header,4) != 48000 ||
            rd32(header,8) != burst || rd32(header,12) == 0)
            throw FormatError("DAPX: invalid opening audio header");
        const auto* codec = avcodec_find_decoder_by_name("ac3");
        if (!codec || !(context_ = avcodec_alloc_context3(codec)) || !(packet_ = av_packet_alloc()) ||
            !(frame_ = av_frame_alloc()) || avcodec_open2(context_,codec,nullptr) < 0)
            throw FormatError("AC-3 decoder unavailable");
        count_ = rd32(header,12);
        read_ = std::move(read);
        info.audio_rate = 48000;
        info.audio_channels = channels;
        info.audio_seconds = double(count_) * samples / info.audio_rate;
    }

    size_t read(s16* pcm,size_t frames) override {
        size_t done = 0;
        while (done < frames) {
            if (cursor_ == samples) {
                if (index_ == count_) break;
                decode();
            }
            const size_t n = std::min(frames - done, size_t(samples - cursor_));
            for (int c=0; c<channels; ++c) {
                const float* src = reinterpret_cast<const float*>(frame_->extended_data[c]) + cursor_;
                for (size_t i=0; i<n; ++i)
                    pcm[(done+i)*channels+c] = s16(std::lround(std::clamp(src[i]*32768.f,-32768.f,32767.f)));
            }
            done += n;
            cursor_ += int(n);
        }
        return done;
    }
};
#endif
} // namespace

bool has_ac3_decoder() {
#ifdef TT_HAVE_AC3
    return avcodec_find_decoder_by_name("ac3") != nullptr;
#else
    return false;
#endif
}

std::unique_ptr<Movie> open_movie(Vfs& vfs,const std::string& path,const gt4r::menu::MovieFaceSettings& face) {
    const auto sound = movie_sound(face);
    const auto open = [&](int track,std::unique_ptr<Movie::AudioDecoder> decoder = {}) {
        auto stream = vfs.open_stream(path);
        if (!stream) throw FormatError("Movie not found: " + path);
        return std::make_unique<Movie>(std::move(stream->read),stream->size,track,std::move(decoder));
    };
    if (sound.kind == 2) {
#ifdef TT_HAVE_AC3
        try {
            auto movie = open(sound.track,std::make_unique<Dapx>());
            if (movie->info().has_audio) {
                LOG_INFO("Movie %s: Dolby Digital 5.1",path.c_str());
                return movie;
            }
        } catch (const FormatError& e) {
            LOG_WARN("Movie %s: %s",path.c_str(),e.what());
        }
#endif
        LOG_INFO("Movie %s: Dolby Digital unavailable, using standard audio",path.c_str());
    }
    return open(sound.kind ? sound.track : -2); // no private stream matches -2
}
} // namespace tt
