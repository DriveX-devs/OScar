#ifndef BASICSENSORREADER_H
#define BASICSENSORREADER_H

#include <atomic>
#include <thread>
#include "LDMmap.h"
#include "gpsc.h"
#include "dbcReader.h"

extern std::atomic<bool> terminatorFlag;
extern int shutdown_fd;

class BasicSensorReader
{
public:
    typedef enum classification{
        UNKNOWN = 0,
        CAR = 1,
        SEMI = 2,
        CYCLE = 3,
        NOT_DEFINED = 4,
    }classification_t;

    BasicSensorReader(std::string interface, ldmmap::LDMMap* ldm, VDPGPSClient* gpsc, int vehicleID);
    ~BasicSensorReader();
    bool startReader();
    void stopReader();
    void setLDMmap(ldmmap::LDMMap* ldm){m_LDM = ldm;}
    std::string getInterface(){return m_interface;}
    ldmmap::LDMMap* getLDMmap(){return m_LDM;}
    VDPGPSClient* getGPSClient(){return m_gpsc_ptr;}
    void readerLoop();
    bool getThreadRunning(){return !*m_stopthread;}
    int getCanSocket(){return m_can_socket;}
    int getStationID(){return m_stationID;}
    void setEnableClassification(bool enable){m_enable_classification = enable;}
    void setVerbose(bool verbose){m_verbose = verbose;}
    void setCANdbInfo(CAN_SENSOR_SIGNAL_INFO_t can_db_sensor_info, std::vector<uint32_t> can_db_id_info) {m_can_db_sensor_info = can_db_sensor_info; m_can_db_id_info = can_db_id_info; m_can_db_info_set = true;}

private:

    uint64_t computeTimestamp();

    std::string m_interface;
    ldmmap::LDMMap* m_LDM;
    VDPGPSClient *m_gpsc_ptr;
    int m_stationID;

    int m_can_socket = -1;
    std::atomic<bool> *m_stopthread;

    bool m_enable_classification = false;
    bool m_verbose = false;

    CAN_SENSOR_SIGNAL_INFO_t m_can_db_sensor_info;
    std::vector<uint32_t> m_can_db_id_info;
    bool m_can_db_info_set = false;

    void reader_thread();
};
#endif //BASICSENSORREADER_H
