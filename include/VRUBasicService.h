#ifndef VRUBasicService_h
#define VRUBasicService_h

#include "gpsc.h"
#include "LDMmap.h"
#include "asn1cpp/Seq.hpp"
#include "asn1cpp/Setter.hpp"
#include "asn1cpp/SequenceOf.hpp"
#include "btp.h"
#include "MetricSupervisor.h"
#include <functional>
#include <atomic>
#include <thread>
#include <set>
#include <unordered_map>
#include <tuple>
#include <vector>

#define MAX_TIP_MAP_TIME 10000 // Maximum time in milliseconds to keep TIP values in the map (10 seconds)
#define DELTA_TIP 0.1 // minTrajectoryInterceptionProbChangeThreshold (ETSI TS 103 300-3, Table 17)

extern "C" {
  #include "VAM.h"
}

typedef enum{
    VAM_NO_ERROR = 0,
    VAM_WRONG_INTERVAL = 1,
    VAM_ALLOC_ERROR = 2,
    VAM_ASN1_UPER_ENC_ERROR = 3,
    VAM_CANNOT_SEND = 4,
} VRUBasicService_error_t;

typedef enum{
    VRU_ROLE_OFF = 0,
    VRU_ROLE_ON = 1,
} VRURole_t;

typedef enum{
    VRU_IDLE = 0,
    VRU_ACTIVE_STANDALONE = 1,
    VRU_ACTIVE_CLUSTER_LEADER = 2,
    VRU_PASSIVE = 3,
} VRUClusteringstate_t;

typedef enum{
    NOT_VALID = -1,
    DISSEMINATION_START = 0,
    MAX_TIME_ELAPSED = 1,
    HEADING_CHANGE = 2,
    POSITION_CHANGE = 3,
    SPEED_CHANGE = 4,
    SAFE_DISTANCES = 5,
    TIP_TRIGGER = 6,
} triggcond_t;

typedef struct distance {
    double longitudinal,lateral,vertical;
    StationId_t ID;
    StationType_t station_type;
    bool safe_dist;
} distance_t;

extern std::atomic<bool> terminatorFlag;
extern int shutdown_fd;

class VRUBasicService
{
public:
    VRUBasicService();
    
    void setPriority(int priority) {m_priority = (uint8_t) priority;}
    
    void setStationProperties(unsigned long fixed_stationid,long fixed_stationtype);
    void setLogfile(std::string filename) {m_log_filename=filename;}

    std::vector<distance_t> get_min_distance(ldmmap::LDMMap* LDM);
    void setStationID(unsigned long fixed_stationid);
    void setStationType(long fixed_stationtype);
    void setLDM(ldmmap::LDMMap* LDM){m_LDM = LDM;}
    void setBTP(btp* btp){m_btp = btp;}
    void setVRUdp(VDPGPSClient* VRUdp) {m_VRUdp=VRUdp;}
    void setMetricSupervisor(MetricSupervisor *met_sup_ptr) {m_met_sup_ptr = met_sup_ptr;}
    void setPositionThreshold(double pos_th) {m_pos_th=pos_th;}
    void setSpeedThreshold(double speed_th) {m_speed_th=speed_th;}
    void setHeadingThreshold(double head_th) {m_head_th=head_th;}
    void setSafeLateralDistance(double safe_lat_d) {m_lat_safe_d = safe_lat_d;}
    void setSafeVerticalDistance(double safe_vert_d) {m_vert_safe_d = safe_vert_d;}

    // Trajectory Interception Probability (TIP) - ETSI TS 103 300-3, clause 6.4.1, condition 5
    void setUseTIP() {m_use_tip=true;}
    void setTIPDecrease(bool enabled) {m_tip_decrease=enabled;}
    void setModality(std::string modality) {m_tip_modality=modality;}
    void setTIPLogFile(std::string filename) {m_tip_log_filename=filename;}

    void force20HzFreq() {m_force_20Hz_freq=true;}
    void disable20HzFreq() {m_force_20Hz_freq=false;}

    void force10HzFreq() {m_force_10Hz_freq=true;}
    void disable10HzFreq() {m_force_10Hz_freq=false;}

    void startVamDissemination();
    void startVamDissemination(int desync_ms);
    uint64_t terminateDissemination();
    
    const long T_GenVamMin_ms = 100;
    const long T_GenVamMax_ms = 5000;

    uint64_t get_VAM_sent() {return m_vam_sent;};

private:
    const size_t m_MaxPHLength = 23;
    
    std::string printMinDist(double minDist);
    void initDissemination();
    void checkVamConditions();
    bool checkVamRedundancyMitigation();

    VRUBasicService_error_t generateAndEncodeVam();
    
    int64_t computeTimestampUInt64();

    btp* m_btp;

    ldmmap::LDMMap* m_LDM;
    
    long m_T_GenVam_ms;
    long m_T_CheckVamGen_ms;
    int64_t lastVamGen;

    int16_t m_N_GenVam_red;
    int16_t m_N_GenVam_max_red;
    
    StationId_t m_station_id;
    StationType_t m_stationtype;

    VDPGPSClient* m_VRUdp;

    // Previous VAM relevant values
    double m_prev_heading;
    VDPGPSClient::VRU_position_latlon_t m_prev_pos;
    double m_prev_speed;

    // Triggering conditions thresholds
    double m_pos_th;
    double m_speed_th;
    double m_head_th;

    // Safe distances
    double m_long_safe_d;
    double m_lat_safe_d;
    double m_vert_safe_d;

    // Statistic: number of VAMs successfully sent since the VRU Basic Service has been started
    // The VRU Basic Service can count up to 18446744073709551615 (UINT64_MAX) VAMs
    uint64_t m_vam_sent;

    // Statistics: number of VAMs sent per triggering conditions
    uint64_t m_pos_sent;
    uint64_t m_speed_sent;
    uint64_t m_head_sent;
    uint64_t m_safedist_sent;
    uint64_t m_time_sent;
    
    // Logging file
    std::string m_log_filename;
    FILE *m_logfile_file;

    // Triggering condition
    triggcond_t m_trigg_cond;

    // Variable containing the distance of the nearest vehicle and pedestrian from the current pedestrian
    std::vector<distance_t> m_min_dist;

    // Set of the ITS-S inside the safe distance "cube" of the ego VRU, at the last call of get_min_distance(), and when the last VAM was transmitted
    std::set<uint64_t> m_safe_dist_inside;
    std::set<uint64_t> m_safe_dist_reported;

    // VRU state variables
    int m_VRU_role;
    int m_VRU_clust_state;
    
    std::atomic<bool> *m_terminateFlag;
    int m_clockFd;

    std::mutex m_vam_gen_mutex;

    // Metric Supervisor pointer
    MetricSupervisor *m_met_sup_ptr = nullptr;

    long m_T_next_dcc = -1;
    uint8_t m_priority = 0;

    // TIP: computation from the LDM, map management and selection of the (up to 8) TIPs to be reported
    void updateTIPs();
    void addNewTIPToMap(uint64_t id, double time, double tip);
    void updatePreviousSentTIPOnMap(uint64_t id, double previous_tip);
    void cleanTIPMap(double time);
    void searchFirstEightTIPs();

    bool m_use_tip = false;
    bool m_tip_decrease = true; // Both the increases and the decreases of the TIP trigger a VAM by default
    std::string m_tip_modality = "exp";
    double m_TTC_max = 4.0, m_TTC_min = 1.0, m_STC_min = 5.0, m_TTC_k = 0.27, m_TTC_sigma = 2.0;
    double m_tip_horizon = 5.0, m_sigmoid_phi = 30.0, m_sigmoid_slope = 1.5, m_sigmoid_midpoint = 2.5;
    // cpa model: {position [m], VRU speed [m/s], VRU heading [deg], vehicle speed [m/s], vehicle heading [deg], tail scale, tail weight}
    // Field placeholders, to be calibrated from the TIP log file
    double m_cpa_sigma[7] = {1.0, 0.5, 20.0, 1.6, 5.0, 10.5, 0.40};
    // For each remote station: time of the last evaluation [ms], current TIP (-1 if unavailable), TIP lastly reported in a VAM
    std::unordered_map<uint64_t, std::tuple<double, double, double>> m_tip_map;
    std::vector<std::tuple<uint64_t, double>> m_tip_array;
    uint64_t m_tip_sent = 0;
    std::string m_tip_log_filename = "";
    FILE *m_tip_logfile_file = nullptr;

    bool m_force_20Hz_freq=false;
    bool m_force_10Hz_freq=false;
};

#endif /* VRUBasicService_h */

