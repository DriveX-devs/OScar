// Kinematic heading filter (optional, disabled by default)
//
// The heading taken from a GNSS receiver is its course over ground, which is noise when the vehicle is
// stopped or creeping: it can jump by tens of degrees between two consecutive samples, and it can turn
// unavailable and then available again. Each of these jumps looks like a heading change of more than
// 4 degrees and triggers a CAM (ETSI EN 302 637-2, clause 6.1.3, condition 1a) that no real manoeuvre
// justifies.
//
// A car cannot turn arbitrarily fast: its yaw rate is bounded by its minimum turning radius at low speed
// and by the lateral acceleration it can sustain at high speed:
//
//     yaw_rate_max = min( v / R_min , a_lat_max / v )        [rad/s], 0 when v = 0
//
// The filter lets the heading follow the raw one, but never faster than this bound:
//   - when the vehicle is stopped the last heading is held;
//   - when the raw heading is unavailable the last heading is held (it is reported as unavailable only
//     until a first reliable sample is seen, i.e. one taken at a speed of at least initSpeed);
//   - a real turn is followed without delay, as it is by definition slower than the bound.
//
// The filtered heading is meant to be used both in the triggering condition checks and in the messages,
// so that the generation rules of the standard are applied as they are, on a plausible heading.
//
// The state is shared by all the VDPGPSClient objects of the process (thread-safe), so that every service
// reads the same heading. The time between two calls is measured here with a monotonic clock, so the
// filter can be called at any rate and from any thread.

#ifndef OSCAR_HEADINGFILTER_H
#define OSCAR_HEADINGFILTER_H

#include <chrono>
#include <cmath>
#include <mutex>

class HeadingFilter {
    public:
        // Default parameters: a passenger car (kerb-to-kerb turning radius of about 5-6 m) and a lateral
        // acceleration well above normal driving (about 0.4 g)
        static constexpr double defaultMinTurningRadius_m = 6.0;
        static constexpr double defaultMaxLateralAcc_mps2 = 4.0;
        static constexpr double defaultInitSpeed_mps = 1.0;

        HeadingFilter() {}

        void enable(double minTurningRadius_m = defaultMinTurningRadius_m,
                    double maxLateralAcc_mps2 = defaultMaxLateralAcc_mps2,
                    double initSpeed_mps = defaultInitSpeed_mps) {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_minTurningRadius_m = minTurningRadius_m > 0 ? minTurningRadius_m : defaultMinTurningRadius_m;
            m_maxLateralAcc_mps2 = maxLateralAcc_mps2 > 0 ? maxLateralAcc_mps2 : defaultMaxLateralAcc_mps2;
            m_initSpeed_mps = initSpeed_mps >= 0 ? initSpeed_mps : defaultInitSpeed_mps;
            m_initialized = false;
            m_enabled = true;
        }

        void disable() {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_enabled = false;
            m_initialized = false;
        }

        bool isEnabled() {
            std::lock_guard<std::mutex> lock(m_mutex);
            return m_enabled;
        }

        // Maximum yaw rate [deg/s] a vehicle can have at a given speed [m/s]
        double maxYawRate_degps(double speed_mps) {
            std::lock_guard<std::mutex> lock(m_mutex);
            return maxYawRateUnlocked(speed_mps);
        }

        // Filters one heading sample.
        //   rawHeading_deg : heading from the positioning source [degrees, 0-360], used only if rawAvailable
        //   speed_mps      : current speed [m/s], used only if speedAvailable
        //   filtered_deg   : output, filtered heading [degrees, 0-360)
        // Returns true if filtered_deg is valid, false if the heading shall be considered unavailable.
        // When the filter is disabled it is transparent (filtered_deg = rawHeading_deg, returns rawAvailable).
        bool filter(double rawHeading_deg, bool rawAvailable, double speed_mps, bool speedAvailable, double &filtered_deg) {
            return filterAt(rawHeading_deg, rawAvailable, speed_mps, speedAvailable, filtered_deg,
                            std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count());
        }

        // Same as filter(), with the time of the sample given by the caller [s, any monotonic origin]
        bool filterAt(double rawHeading_deg, bool rawAvailable, double speed_mps, bool speedAvailable,
                      double &filtered_deg, double now_s) {
            std::lock_guard<std::mutex> lock(m_mutex);

            if(!m_enabled) {
                filtered_deg = rawHeading_deg;
                return rawAvailable;
            }

            if(!m_initialized) {
                // The first heading is accepted only when the vehicle moves fast enough for it to be meaningful.
                // If the speed is not known, there is nothing to judge the heading with: it is accepted as it is.
                if(rawAvailable && (!speedAvailable || speed_mps >= m_initSpeed_mps)) {
                    m_heading_deg = normalize(rawHeading_deg);
                    m_last_s = now_s;
                    m_initialized = true;
                    filtered_deg = m_heading_deg;
                    return true;
                }
                return false;
            }

            double dt_s = now_s - m_last_s;
            if(dt_s < 0) {
                dt_s = 0;
            }
            m_last_s = now_s;

            if(rawAvailable) {
                // Shortest signed angle from the filtered heading to the raw one, in (-180, 180]
                double diff = normalize(rawHeading_deg) - m_heading_deg;
                if(diff > 180.0) {
                    diff -= 360.0;
                } else if(diff <= -180.0) {
                    diff += 360.0;
                }

                if(speedAvailable) {
                    double maxStep = maxYawRateUnlocked(speed_mps) * dt_s;
                    if(diff > maxStep) {
                        diff = maxStep;
                    } else if(diff < -maxStep) {
                        diff = -maxStep;
                    }
                }
                // Without a speed the bound cannot be computed: the raw heading is followed as it is

                m_heading_deg = normalize(m_heading_deg + diff);
            }
            // Raw heading unavailable: the last heading is held

            filtered_deg = m_heading_deg;
            return true;
        }

    private:
        static double normalize(double heading_deg) {
            double h = std::fmod(heading_deg, 360.0);
            if(h < 0) {
                h += 360.0;
            }
            return h;
        }

        double maxYawRateUnlocked(double speed_mps) const {
            double v = std::fabs(speed_mps);
            if(v <= 0.0) {
                return 0.0;
            }
            double byRadius = v / m_minTurningRadius_m;
            double byLateralAcc = m_maxLateralAcc_mps2 / v;
            return (byRadius < byLateralAcc ? byRadius : byLateralAcc) * 180.0 / M_PI;
        }

        std::mutex m_mutex;
        bool m_enabled = false;
        bool m_initialized = false;
        double m_minTurningRadius_m = defaultMinTurningRadius_m;
        double m_maxLateralAcc_mps2 = defaultMaxLateralAcc_mps2;
        double m_initSpeed_mps = defaultInitSpeed_mps;
        double m_heading_deg = 0.0;
        double m_last_s = 0.0;
};

#endif // OSCAR_HEADINGFILTER_H
