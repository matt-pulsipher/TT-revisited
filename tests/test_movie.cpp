// Verify the sound paths behind MovieFace with the mounted owner's disc.
#include "tt/assets.h"
#include "tt/movie.h"
#include "base/file.h"
#include "formats/ads.h"
#include "formats/pss.h"
#include "gt4r/formats/movie_tracks.h"
#include "vfs/vfs.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>

namespace {
using namespace gt3r;
void check(bool ok,const std::string& label) { if (!ok) throw FormatError(label); }

void film(Vfs& vfs,const std::string& path,bool opening,s64 first_pts,bool shared_id) {
    gt4r::menu::MovieFaceSettings face;
    face.ac3 = true;
    face.audio_track = 2;
    auto silent = tt::open_movie(vfs,path,face);
    check(!silent->info().has_audio,"Muted movies must not start the audio clock");
    video::Frame first;
    check(silent->next_frame(first),"Missing first video picture");

    face.audio = true;
    face.ac3 = false;
    auto normal = tt::open_movie(vfs,path,face);
    // The Japanese openings number BOTH the first ADS stream and
    // Dolby Digital as track zero. The shared player's numeric track
    // filter mixes them. Check those films against the isolated ADS.
    auto reference = shared_id ? nullptr : gt4r::open_movie(vfs,path);
    Bytes stereo;
    std::unique_ptr<AdsStream> isolated;
    if (shared_id) {
        auto source = vfs.open_stream(path);
        PssDemuxer packets(std::move(source->read),source->size);
        PssPacket p;
        while (packets.next(p))
            if (p.stream_id == PssDemuxer::kPrivateStream1 && p.sub_id == 0xff &&
                p.audio_kind == 0xa1 && p.audio_track == 0)
                stereo.insert(stereo.end(),p.data,p.data+p.size);
        isolated = std::make_unique<AdsStream>(AdsHeader::parse(stereo),[&](u64 pos,void* out,size_t n) {
            check(pos <= stereo.size() && n <= stereo.size()-pos,"Short ADS track");
            std::copy_n(stereo.data()+pos,n,static_cast<u8*>(out));
        },false);
    }
    face.ac3 = true;
    auto alternate = tt::open_movie(vfs,path,face);
    const bool digital = opening && tt::has_ac3_decoder();
    const auto& ads = normal->info();
    const auto& sound = alternate->info();
    check(ads.has_audio && ads.audio_channels == 2 && ads.audio_start_pts == first_pts &&
          (!reference || ads.audio_start_pts == reference->info().audio_start_pts),
          "TT ordinary stereo track");
    check(sound.has_audio && sound.audio_channels == (digital ? 6u : 2u) &&
          sound.start_pts == ads.start_pts && sound.audio_start_pts >= 0,"Alternate sound and video clocks");
    check(!digital || (sound.audio_rate == 48000 && sound.audio_start_pts == first_pts),"Dolby Digital rate and PTS");
    video::Frame again;
    check(alternate->next_frame(again) && again.y == first.y && again.pts == first.pts,
          "Sound selection changed the first picture");
    for (auto* movie : {normal.get(),reference.get(),alternate.get()}) if(movie)movie->set_video_enabled(false);
    constexpr size_t chunk = 2081; // crosses both codec frames and PES boundaries
    std::array<s16,chunk*2> a{},b{};
    std::array<s16,chunk*6> c{};
    std::array<int,6> peaks{};
    u64 normal_frames=0,alt_frames=0;
    for (;;) {
        const auto n = normal->read_audio(a.data(),chunk);
        const auto r = reference ? reference->read_audio(b.data(),chunk) : isolated->read(b.data(),chunk);
        check(n == r && std::equal(a.begin(),a.begin()+2*n,b.begin()),"First ADS track differs from reference");
        normal_frames += n;
        const auto m = alternate->read_audio(c.data(),chunk);
        if (!digital) check(n == m && std::equal(a.begin(),a.begin()+2*n,c.begin()),"ADS fallback");
        alt_frames += m;
        for (size_t i=0; i<m*sound.audio_channels; ++i) {
            int& peak = peaks[i%sound.audio_channels];
            peak = std::max(peak,std::abs(int(c[i])));
        }
        if (!n && !m) break;
    }
    std::cout<<path<<" channels="<<sound.audio_channels<<" rate="<<sound.audio_rate
             <<" frames="<<alt_frames<<" ads="<<normal_frames<<" pts="<<sound.audio_start_pts<<" peak=";
    for (unsigned i=0; i<sound.audio_channels; ++i) std::cout<<peaks[i]<<" ";
    std::cout<<'\n';
    check(normal_frames == (opening ? 8013824u : 16877056u),"ADS duration");
    check(alt_frames == (digital ? 8010240u : normal_frames),"Selected track duration");
    check(alt_frames == u64(std::llround(sound.audio_seconds * sound.audio_rate)),
          "Truncated movie track");
    for (unsigned i=0; i<sound.audio_channels; ++i) check(peaks[i]>0,"Empty movie channel");
}
} // namespace

int main(int argc,char** argv) try {
    check(argc==2,"Usage: tt_movie_test <disc>");
    auto file=gt3r::File::open(argv[1]);
    check(bool(file),"Cannot open disc");
    auto image=tt::mount(*file);
    gt3r::Volume vol(image,0,image.size(),"TT.VOL");
    gt3r::Vfs vfs(&vol);
    const auto& disc=tt::release_for_volume(vol);
    const auto root=disc.movies();
    check(gt4r::menu::movie_frame_rate(root)==(disc.video=="PAL"?25.0:30000.0/1001.0),"Menu movie rate");
    for (std::string name : {"opening","openingW","ending"}) {
        const bool opening=name.starts_with("opening");
        const int pts=disc.video=="PAL" ? (opening?5593:5424) :
            !opening ? 4283 : disc.region=="jp" && name=="opening" ? 4459 : 4485;
        film(vfs,gt4r::menu::movie_path(root,name+(disc.region=="us"?"_us":"")),opening,pts,opening && disc.region=="jp");
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
