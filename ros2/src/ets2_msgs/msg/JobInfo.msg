# The SDK job configuration ("job"), as the relay publishes it on /ets2/game/job: latched, once
# when the relay starts and again whenever the configuration changes (a job taken, the cargo
# loaded, the job delivered or cancelled: then the SDK sends it without attributes and active is
# false). Core 0.68.0 counts configurations (state configs_revision), so the relay fetches the
# pipe's configs when that changes; with an older core it fetches them every 2 s.
std_msgs/Header header          # stamp: paused simulation time of the state it was fetched for
bool active                     # false: no job; the fields below are empty, NaN or -1
string cargo_id                 # SDK cargo.id
string cargo                    # SDK cargo (localized name)
float64 cargo_mass_kg           # SDK cargo.mass; NaN unknown
float64 cargo_unit_mass_kg      # SDK cargo.unit.mass; NaN unknown
uint32 cargo_unit_count         # SDK cargo.unit.count; 0 unknown
bool cargo_loaded               # SDK cargo.loaded (always true outside the cargo market)
string source_city_id
string source_city
string source_company_id        # empty for special transport jobs
string source_company
string destination_city_id
string destination_city
string destination_company_id   # empty for special transport jobs
string destination_company
uint64 income                   # expected income without penalties, game currency
# End of the delivery window as absolute game time in minutes (compare VehicleStatus.game_time_min);
# -1 unknown.
int64 delivery_time_min
int64 planned_distance_km       # without ferries; -1 unknown
string job_market               # cargo_market, quick_job, freight_market, external_contracts, external_market
bool special_job                # SDK is.special.job
# Every attribute of the configuration as the core received it, {"name": value} ("name[i]" when
# indexed), so names a later SDK adds are not lost.
string attributes_json
uint64 revision                 # the core's configuration revision (0 before core 0.68.0)
