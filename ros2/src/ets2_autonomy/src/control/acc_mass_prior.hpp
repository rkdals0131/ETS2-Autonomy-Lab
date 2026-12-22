#pragma once
// The SDK gives the cargo's mass but not the trailer's; the trailer figures below are the game's def
// files (def/vehicle/trailer_defs, the trailer accessories and def/cargo).
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <string_view>

// The reference truck alone (Scania S 6x2), measured: drive force against acceleration. Other trucks: the
// median kerb mass of the game's chassis with as many axles (def/vehicle/truck) and the reference's
// 2,150 kg over its own (cabin, engine, fuel).
inline constexpr double acc_truck_alone_kg=11967;
inline double acc_truck_mass_kg(int axles) {return axles<=0 || axles==3?acc_truck_alone_kg:axles==2?9315:15900;}
inline constexpr double acc_known_sigma=0.10;
// Game defs: the reference box trailer (scs.box chassis 6,160 kg + reefer body 2,200 kg). Standard
// semitrailers weigh 5-12 t, HCT and B-double sets up to 19 t.
inline constexpr double acc_trailer_kg=8360,acc_trailer_sigma_kg=3500;
// Game defs: every cargo unit heavier than 12.5 t rides a lowbed, a lowboy or a special transport
// trailer. The lowbeds' and lowboys' payload limits (gross trailer weight minus chassis) and chassis
// masses, by payload; the last is the heaviest.
struct AccLowTrailer {double payload_kg,mass_kg;};
inline constexpr double acc_low_trailer_unit_kg=12500;
inline constexpr std::array<AccLowTrailer,5> acc_low_trailers{{{25300,7700},{29500,9500},{45500,13500},{64000,15000},{69000,30000}}};
// Game defs (dlc_oversize): a cargo above every payload limit there (up to 80 t, czl_es1000) is special
// transport, on a lowbed or lowloader whose chassis trailer_mass is 13.5-35 t.
inline constexpr double acc_special_trailer_min_kg=13500,acc_special_trailer_max_kg=35000;

// The SDK job (/ets2/game/job): job active, cargo loaded, cargo.mass, cargo.unit.mass.
struct AccCargo {bool active=false,loaded=false;double mass_kg=NAN,unit_mass_kg=NAN;};
struct AccMassPrior {double kg=0,sigma_kg=0;};   // kg 0: unknown (the generated ACC starts at 20.3 t)

// The heavy chassis by the SDK's trailer id and axle count (def/vehicle/trailer_defs chassis_mass; the 7+3 and
// longer ones def/vehicle/trailer trailer_mass). None for the rest: their body decides.
inline std::optional<double> acc_trailer_mass_kg(std::string_view id,int axles) {
    if(id.starts_with("scs_lowbed")) return axles<=2?7700:axles==3?9500:axles==4?13500:axles==5?15000:20000;
    if(id.starts_with("scs_lowloader")) return axles<=2?12000:axles==3?18000:axles==4?24000:axles==5?30000:35000;
    return std::nullopt;
}

// since_trailer_s: seconds since the last trailer pose (infinite: none yet; NaN: not known).
// trailer_kg: the trailer's own mass when its chassis is known (acc_trailer_mass_kg).
inline AccMassPrior acc_mass_prior(double since_trailer_s,const std::optional<AccCargo>& job={},double truck_kg=acc_truck_alone_kg,
                                   std::optional<double> trailer_kg={},double no_trailer_s=2) {
    if(since_trailer_s>=no_trailer_s) return {truck_kg,acc_known_sigma*truck_kg};
    if(!(since_trailer_s>=0) || !job) return {};
    double cargo=0;
    if(job->active && job->loaded) {
        if(!(std::isfinite(job->mass_kg) && job->mass_kg>=0)) return {};
        cargo=job->mass_kg;
    }
    double trailer=acc_trailer_kg,trailer_sigma=acc_trailer_sigma_kg;
    if(cargo>0 && job->unit_mass_kg>acc_low_trailer_unit_kg) {
        const auto able=std::find_if(acc_low_trailers.begin(),acc_low_trailers.end(),[&](const AccLowTrailer& t){return t.payload_kg>=cargo;});
        const bool special=able==acc_low_trailers.end();
        const double heaviest=special?acc_special_trailer_max_kg:acc_low_trailers.back().mass_kg;
        const double lightest=special?acc_special_trailer_min_kg:able->mass_kg;
        trailer=(lightest+heaviest)/2;trailer_sigma=std::max((heaviest-lightest)/4,acc_trailer_sigma_kg);
    }
    if(trailer_kg) {trailer=*trailer_kg;trailer_sigma=.15*trailer;}
    const double known=truck_kg+cargo;
    return {known+trailer,std::hypot(acc_known_sigma*known,trailer_sigma)};
}
