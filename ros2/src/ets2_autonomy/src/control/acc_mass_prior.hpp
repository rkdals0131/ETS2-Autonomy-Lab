#pragma once
// The ACC's mass prior (AccMpc::Input::mass_prior_kg) from whether a trailer is connected (drive_speed,
// P1-12 G). No ROS here.
// Without a prior the generated ACC's mass estimator starts at 20.3 t, the reference truck with its
// empty box trailer, and learns only in throttle windows (apps/control/matlab/acc/README.md, the mass
// estimator). The first drive (2026-12-01, 01:13:28) had no trailer and still read 20.3 t after six
// minutes: asked for 0.8 m/s^2 at 58 km/h in 12th gear, the allocator inverted the 20.3 t throttle map to
// full throttle, the gearbox kicked down to 10th and the truck alone (about 12 t) accelerated at 1.6
// m/s^2. Now: no trailer pose for no_trailer_s (2 s: a late message is no uncoupling) gives the
// reference truck alone, 11,967 kg (docs/31: regression over 4,054 samples, R^2 0.946); a trailer gives
// 0 (unknown: neither its mass nor the cargo's is known here), as before. The estimator restarts when
// the prior changes by more than 1 t (coupling, uncoupling) and trusts a prior with a 10 % sigma.
#include <cmath>

inline constexpr double acc_truck_alone_kg=11967;

// since_trailer_s: seconds since the last trailer pose (infinite: none yet; NaN: not known, 0).
inline double acc_mass_prior(double since_trailer_s,double no_trailer_s=2) {
    return since_trailer_s>=no_trailer_s?acc_truck_alone_kg:0;
}
