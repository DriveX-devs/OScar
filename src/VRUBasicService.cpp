//
//  VRUBasicService.cc
//

#include "VRUBasicService.h"
#include "gpsc.h"
#include "LDMmap.h"
#include "asn_utils.h"
#include "utils.h"
#include <future>
#include <chrono>
#include <ctime>
#include <iostream>
#include <cfloat>
#include <cmath>
#include <sys/sysinfo.h>
#include <netinet/ether.h>
#include <algorithm>
#include <arpa/inet.h>

using std::chrono::duration_cast;
using std::chrono::milliseconds;
using std::chrono::seconds;
using std::chrono::system_clock;

// This macro allows the user to schedule the asynchronous execution of a function (fcn) after "msec" milliseconds
#define SCHEDULE(msecs,fcn) \
  (void) std::async(std::launch::async, [&] { \
    std::this_thread::sleep_for(std::chrono::milliseconds(msecs)); \
    fcn(); \
  });

static const double PI_CONST = 3.1415926535897932384626433832795028841971693993751058209;
#define VRUDP_HEADING_UNAVAILABLE -DBL_MAX

// VRU Basic Service constructor
VRUBasicService::VRUBasicService(){
  m_station_id = ULONG_MAX;
  m_stationtype = LONG_MAX;
  m_LDM = nullptr;
  m_btp = nullptr;
  m_VRUdp = nullptr;

  m_T_GenVam_ms = T_GenVamMax_ms;
  m_T_CheckVamGen_ms = T_GenVamMin_ms;

  m_N_GenVam_red = 0;
  m_N_GenVam_max_red = 2;

  m_prev_heading = -1;
  m_prev_speed = -1;
  m_prev_pos.lat = -DBL_MAX;
  m_prev_pos.lon = -DBL_MAX;

  m_pos_th = 4.0;
  m_speed_th = 0.5;
  m_head_th = 4.0;

  m_long_safe_d = -1;
  m_lat_safe_d = 2;
  m_vert_safe_d = 5;

  lastVamGen = -1;

  m_vam_sent = 0;

  m_pos_sent = 0;
  m_speed_sent = 0;
  m_head_sent = 0;
  m_safedist_sent = 0;
  m_time_sent = 0;

  m_VRU_role = VRU_ROLE_ON;
  m_VRU_clust_state = VRU_IDLE;

  m_trigg_cond = NOT_VALID;
  
  m_terminateFlag = &terminatorFlag;
  m_clockFd=-1;

  m_force_10Hz_freq=false;
  m_force_20Hz_freq=false;
  
  // The log file and .csv file are disabled by default
  m_log_filename = "dis";
  m_logfile_file = nullptr;

  m_met_sup_ptr = nullptr;
}

// TODO: fix this function as seems to create a "ghost" vehicle that makes OScar always trigger the safe_distance VAM transmission
std::vector<distance_t>
VRUBasicService::get_min_distance(ldmmap::LDMMap* LDM) {
    std::vector<distance_t> min_distance(2,{MAXFLOAT,MAXFLOAT,MAXFLOAT,(StationId_t)0,(StationType_t)-1,false});
    min_distance[0].station_type = StationType_pedestrian;
    min_distance[1].station_type = StationType_passengerCar;

    // min_inside[0] = whether the pedestrian currently stored in min_distance is inside the safe distances
    // min_inside[1] = whether the vehicle currently stored in min_distance is inside the safe distances
    bool min_inside[2] = {false,false};
    // min_abs_distance[0] = the absolute distance of the pedestrian currently stored in min_distance
    // min_abs_distance[1] = the absolute distance of the vehicle currently stored in min_distance
    double min_abs_distance[2] = {DBL_MAX,DBL_MAX};

    m_safe_dist_inside.clear();

    std::vector<ldmmap::LDMMap::returnedVehicleData_t> selectedStations;

    // Extract all stations from the LDM
    if(m_VRUdp==nullptr) {
        std::cerr << "[ERROR] VRUdp object not initialized. Cannot get the minimum distance. This is a bug. Please report it to the developers." << std::endl;
        return min_distance;
    }
    VDPGPSClient vrudp = *m_VRUdp;
    VDPGPSClient::VRU_position_latlon_t ped_pos = vrudp.getPedPosition();
    LDM->rangeSelect(MAXFLOAT,ped_pos.lat,ped_pos.lon,selectedStations);

    // Reference longitude (center meridian) for the Transverse Mercator projection (used to convert (Lat,Lon) to (x,y))
    double lon0 = ped_pos.lon;

    // Get position and heading of the current pedestrian
    VDPGPSClient::VRU_position_XYZ_t pos_ped = vrudp.convertLatLontoXYZ_TM(ped_pos,lon0);
    double ped_heading = vrudp.getPedHeadingValue();

    // Iterate over all stations present in the LDM
    for(std::vector<ldmmap::LDMMap::returnedVehicleData_t>::iterator it = selectedStations.begin (); it!=selectedStations.end (); ++it) {
        // Skip the ego station
        if(it->vehData.stationID == m_station_id) {
            continue;
        }

        distance_t curr_distance = {MAXFLOAT,MAXFLOAT,MAXFLOAT,(StationId_t)0,(StationType_t)-1,false};
        curr_distance.ID = it->vehData.stationID;
        curr_distance.station_type = it->vehData.stationType;
        VDPGPSClient::VRU_position_latlon_t pos_node;
        VDPGPSClient::VRU_position_XYZ_t pos_node_xyz;

        double node_heading = it->vehData.heading;

        // If no heading is available for neither the remote node, nor the ego node, skip the distance check for this node, and leave the distances
        // to the MAXFLOAT unavailable values
        // We follow this procedure as, to the best of our knowledge, the standard does not specify what to do for unavailable heading values
        if(node_heading==LDM_HEADING_UNAVAILABLE && ped_heading==VRUDP_HEADING_UNAVAILABLE) {
            continue; // Go to the next node, skipping the distance check for the current node that will not be considered for the min_distance computation
        }

        // If a node has no defined heading (but we can get a heading value for the current ego node), consider the heading of the ego node (VRU)
        // instead of the one of the remote node (VRU or vehicle)
        // We follow this procedure as, to the best of our knowledge, the standard does not specify what to do for unavailable heading values
        if(node_heading==LDM_HEADING_UNAVAILABLE) {
            node_heading = ped_heading;
        }

        pos_node.lon = it->vehData.lon;
        pos_node.lat = it->vehData.lat;
        if(it->vehData.elevation != AltitudeValue_unavailable) {
            pos_node.alt = it->vehData.elevation;
            pos_node_xyz = vrudp.convertLatLontoXYZ_TM(pos_node,lon0);
        } else {
            pos_node_xyz = vrudp.convertLatLontoXYZ_TM(pos_node,lon0);
        }

        // Computation of the distances
        // Old method: kept just for reference
        // curr_distance.lateral = abs((pos_node_xyz.x - pos_ped.x)*cos(ped_heading));
        // curr_distance.longitudinal = abs((pos_node_xyz.y - pos_ped.y)*cos(ped_heading));
        // curr_distance.vertical = abs(pos_node_xyz.z - pos_ped.z);

        // New method with angles computation
        // According to ETSI TS 103 300-2 V2.1.1 (2020-05):
        // Longitudinal Distance (LoD): estimated distance between the VRU and the vehicle along the direction of the vehicle heading
        // Lateral Distance (LaD): estimated distance between the VRU and the vehicle perpendicular to the direction of the vehicle heading
        // Vertical Distance (VD): estimated distance in vertical direction (height) between the VRU and the vehicle
        double node_distance = sqrt((pos_node_xyz.x-pos_ped.x)*(pos_node_xyz.x-pos_ped.x)+(pos_node_xyz.y-pos_ped.y)*(pos_node_xyz.y-pos_ped.y));
        if(pos_ped.y==pos_node_xyz.y && pos_ped.x==pos_node_xyz.x) {
            curr_distance.longitudinal=0;
            curr_distance.lateral=0;
        } else {
            curr_distance.longitudinal = abs(node_distance*cos((PI_CONST/2.0)-DEG_2_RAD_ASN_UTILS(node_heading)-atan2(pos_ped.y-pos_node_xyz.y,pos_ped.x-pos_node_xyz.x)));
            curr_distance.lateral = abs(node_distance*sin((PI_CONST/2.0)-DEG_2_RAD_ASN_UTILS(node_heading)-atan2(pos_ped.y-pos_node_xyz.y,pos_ped.x-pos_node_xyz.x)));
        }
        curr_distance.vertical = abs(pos_node_xyz.z - pos_ped.z);

        if(vrudp.getDebugPrintsState() == true) {
            fprintf(stdout,"[DEBUG - Safe Dist] long=%.7lf, lat=%.7lf, vert=%.7lf, h=%.2lf, n_d=%.2lf (%.2lf),"
                           "x_V=%.4lf, y_V=%.7lf, x_P=%.4lf, y_P=%.7lf, lat_V=%.7lf, lon_V=%.7lf, angle=%.3lf deg, beta_ang=%.3lf deg, sum_ang=%.3lf\n",
                    curr_distance.longitudinal,curr_distance.lateral,curr_distance.vertical,node_heading,node_distance,
                    haversineDist(pos_node.lat,pos_node.lon,ped_pos.lat,ped_pos.lon),
                    pos_node_xyz.x,pos_node_xyz.y,pos_ped.x,pos_ped.y,pos_node.lat,pos_node.lon,
                    RAD_2_DEG_ASN_UTILS((PI_CONST/2.0)-DEG_2_RAD_ASN_UTILS(node_heading)-atan2(pos_ped.y-pos_node_xyz.y,pos_ped.x-pos_node_xyz.x)),
                    RAD_2_DEG_ASN_UTILS(atan2(pos_ped.y-pos_node_xyz.y,pos_ped.x-pos_node_xyz.x)),
                    node_heading+RAD_2_DEG_ASN_UTILS(atan2(pos_ped.y-pos_node_xyz.y,pos_ped.x-pos_node_xyz.x))+RAD_2_DEG_ASN_UTILS((PI_CONST/2.0)-DEG_2_RAD_ASN_UTILS(node_heading)-atan2(pos_ped.y-pos_node_xyz.y,pos_ped.x-pos_node_xyz.x)));
        }

        // Here we select the station to be stored for each type (index 0: pedestrians, index 1: all the other ITS-S)
        // A station inside the safe distances (lateral, longitudinal and vertical thresholds satisfied simultaneously) is always
        // preferred to a station outside them, so that the safe distance condition is detected if at least one station satisfies it;
        // among the stations which are all inside (or all outside) the safe distances, the nearest one is kept
        
        // The station type is used to select the index of the min_distance vector, which contains the minimum distance for each type of station
        int idx = (curr_distance.station_type == StationType_pedestrian)?0:1;
        // Check if the current remote ITS-S is inside the safe distances
        bool curr_inside = curr_distance.lateral < m_lat_safe_d && curr_distance.longitudinal < m_long_safe_d && curr_distance.vertical < m_vert_safe_d;
        // Compute the absolute distance of the current remote ITS-S from the ego VRU
        double curr_abs_distance = sqrt(curr_distance.lateral*curr_distance.lateral+curr_distance.longitudinal*curr_distance.longitudinal+curr_distance.vertical*curr_distance.vertical);

        // Implementation of ETSI TS 103 300-3, clause 6.4.1, condition 7: only the "new" stations which satisfy the safe distances condition
        // "after the lastly transmitted VAM" shall trigger a VAM. A station which was already inside the safe distances when the
        // last VAM was transmitted is therefore not considered, until it is found outside the safe distances at the time of a VAM transmission
        if(curr_inside) {
            m_safe_dist_inside.insert(curr_distance.ID);
            if(m_safe_dist_reported.count(curr_distance.ID) > 0) {
                continue;
            }
        }
        
        // Update the minimum distance for the current station type if the current station is inside the safe distances and 
        // the previous minimum distance was outside, or if both are inside (or both are outside) and the current station is closer than the previous minimum distance
        if((curr_inside && !min_inside[idx]) || (curr_inside == min_inside[idx] && curr_abs_distance < min_abs_distance[idx])) {
            min_distance[idx].lateral = curr_distance.lateral;
            min_distance[idx].longitudinal = curr_distance.longitudinal;
            min_distance[idx].vertical = curr_distance.vertical;

            min_distance[idx].ID = curr_distance.ID;

            min_inside[idx] = curr_inside;
            min_abs_distance[idx] = curr_abs_distance;
        }
    }

    return min_distance;
}

void VRUBasicService::setStationProperties(unsigned long fixed_stationid, long fixed_stationtype){
  m_station_id = fixed_stationid;
  m_stationtype = fixed_stationtype;
}

void VRUBasicService::setStationID(unsigned long fixed_stationid){
  m_station_id = fixed_stationid;
}

void VRUBasicService::setStationType(long fixed_stationtype){
  m_stationtype = fixed_stationtype;
}

void VRUBasicService::startVamDissemination(){
  
  // Error check
  if(m_btp==nullptr) {
    fprintf(stderr,"Error: no BTP object has been set. The VAM dissemination will not start.\n");
    return;
  }
  
  //if(m_VRU_clust_state==VRU_IDLE && m_VRU_role==VRU_ROLE_ON){
  SCHEDULE(0,initDissemination);
  m_VRU_clust_state = VRU_ACTIVE_STANDALONE;
  //}

  while(*m_terminateFlag==false); // Disseminate VAMs
}

void VRUBasicService::startVamDissemination(int desync_ms){
  
  // Error check
  if(m_btp==nullptr) {
    fprintf(stderr,"Error: no BTP object has been set. The VAM dissemination will not start.\n");
    return;
  }
  
  if(m_VRU_clust_state==VRU_IDLE && m_VRU_role==VRU_ROLE_ON){
    SCHEDULE(desync_ms,initDissemination);
    m_VRU_clust_state = VRU_ACTIVE_STANDALONE;
  }

  while(*m_terminateFlag==false); // Disseminate VAMs
}

std::string VRUBasicService::printMinDist(double minDist) {
    return ((minDist>-DBL_MAX && minDist<MAXFLOAT) ? std::to_string(minDist) : "unavailable");
}

void VRUBasicService::initDissemination(){
  m_trigg_cond = DISSEMINATION_START;
  #pragma GCC diagnostic push
  #pragma GCC diagnostic ignored "-Wunused-variable"
  VRUBasicService_error_t vam_error = generateAndEncodeVam();
  #pragma GCC diagnostic pop

  //if((m_VRU_clust_state==VRU_ACTIVE_STANDALONE || m_VRU_clust_state==VRU_ACTIVE_CLUSTER_LEADER) && m_VRU_role==VRU_ROLE_ON)
  SCHEDULE(m_T_CheckVamGen_ms, checkVamConditions);
  terminateDissemination();
}

void VRUBasicService::checkVamConditions(){
  int64_t now = computeTimestampUInt64()/NANO_TO_MILLI;
  VRUBasicService_error_t vam_error;
  bool condition_verified;
  bool redundancy_mitigation;
  bool vamredmit_verified;
  // Flags set when the heading, the position or the speed becomes available again, after the previous VAM was sent with an unavailable value
  bool head_restored;
  bool pos_restored;
  bool speed_restored;
  // Flag set when the current position is available
  bool pos_avail;
  double currHead;
  double currSpeed;
  VDPGPSClient::VRU_position_latlon_t currPos;
  long int time_difference;
  double head_diff=-1;
  double pos_diff=-1;
  double speed_diff=-1;
  
  // Create a new timer to periodically check the VAM conditions, according to the standard
  struct pollfd socketMon[2];
  
  // The last argument of timer_fd_create should be in microseconds
  if(m_force_20Hz_freq) {
      // Force 20 Hz VAM transmission
      if (timer_fd_create(socketMon[0], m_clockFd, 50 * 1e3) < 0) {
          std::cerr << "[ERROR] Fatal error! Cannot create timer for the VAM dissemination" << std::endl;
          terminateDissemination();
          return;
      }
  } else if (m_force_10Hz_freq) {
    // Force 10 Hz VAM transmission
      if (timer_fd_create(socketMon[0], m_clockFd, 100 * 1e3) < 0) {
          std::cerr << "[ERROR] Fatal error! Cannot create timer for the VAM dissemination" << std::endl;
          terminateDissemination();
          return;
      }
  } else {
    // The last argument of timer_fd_create should be in microseconds
    if(timer_fd_create(socketMon[0], m_clockFd, m_T_CheckVamGen_ms*1e3)<0) {
      std::cerr << "[ERROR] Fatal error! Cannot create timer for the VAM dissemination" << std::endl;
      terminateDissemination();
      return;
    }
  }
  // Monitor shutdown fd
	socketMon[1].fd=shutdown_fd;
	socketMon[1].revents=0;
	socketMon[1].events=POLLIN;

  POLL_DEFINE_JUNK_VARIABLE();
  
  // If the print on log file is enabled, create the log file
  if(m_log_filename!="dis" && m_log_filename!="") {
    m_logfile_file=fopen(m_log_filename.c_str(),"w");
    if(m_logfile_file==nullptr) {
      perror("[ERROR] Cannot open the VAM log file");
    }
  }
  
  // The dissemination goes on until it is interrupted
  while(*m_terminateFlag == false) {
    if(poll(socketMon,2,-1)>0) {
			if(socketMon[1].revents>0) {
				break;
			} else if(socketMon[0].revents>0) {
        POLL_CLEAR_EVENT(m_clockFd);
        // Initializing
        condition_verified=false;
        vamredmit_verified=false;
        redundancy_mitigation=false;
        head_restored=false;
        pos_restored=false;
        speed_restored=false;
        std::string data_head="";
        std::string data_pos="";
        std::string data_speed="";
        std::string data_safed="";
        std::string data_vamredmit="";
        std::string data_time="";
            
        // If no initial VAM has been triggered before checkVamConditions() has been called, throw an error
        if(m_prev_heading==-1 || m_prev_speed==-1 || m_prev_pos.lat==-DBL_MAX || m_prev_pos.lon==-DBL_MAX) {
          std::cerr << "Error. checkVamConditions() was called before sending any VAM and this is not allowed." << std::endl;
          terminateDissemination();
          break;
          //throw std::runtime_error("Error. checkVamConditions() was called before sending any VAM and this is not allowed.");
        }
            
        // Check if redundancy mitigation has to be applied
        if(m_N_GenVam_red == 0) {
            redundancy_mitigation = checkVamRedundancyMitigation ();
        }
          
        /*
        * ETSI TS 103 300-3 V2.2.1 chap. 8 table 17 (no DCC)
        * One of the following ITS-S dynamics related conditions is given:
        */

        if(m_force_20Hz_freq || m_force_10Hz_freq) {
            auto vam_result = generateAndEncodeVam();

            if(vam_result==VAM_NO_ERROR)
            {
                condition_verified=true;
            } else {
                std::cerr << "Cannot generate VAM. Error code: " << std::to_string(vam_result) << std::endl;
            }

            goto goto_print;
        }

        /* 1a)
        * The absolute difference between the current heading of the originating
        * ITS-S and the heading included in the VAM previously transmitted by the
        * originating ITS-S exceeds 4°;
        */
        currHead=(double)m_VRUdp->getPedHeadingValue();
        
        if(currHead != (double)HeadingValue_unavailable && abs(currHead) < abs(-DBL_MAX)) { // Check if the heading has an out of range value
          // The difference is computed only when the heading included in the previous VAM was available, since m_prev_heading
          // stores the ETSI "unavailable" value (and not a real heading) when that VAM was sent without a valid heading
          head_restored = (m_prev_heading == (double)HeadingValue_unavailable);
          head_diff = head_restored ? 0.0 : currHead - m_prev_heading;
          head_diff += (head_diff>180.0) ? -360.0 : (head_diff<-180.0) ? 360.0 : 0.0;

          // Create the data for the log print
              data_head="[HEADING] HeadingUnavailable="+std::to_string((float)HeadingValue_unavailable/10)+" PrevHead="+std::to_string(m_prev_heading)+" CurrHead="+std::to_string(currHead)+" HeadDiff="+std::to_string(head_diff)+"\n";
              
          // A VAM is generated also when the heading is available again after a VAM sent without a valid heading, so that the new
          // heading value is sent as soon as possible, without waiting for another triggering condition (which may take up to T_GenVamMax)
          // This can be useful to restore VAM transmission after periods of data unavailability, without having to wait for 5 seconds, that is a long time especially for safety-critical applications using VAMs
          if (head_diff > m_head_th || head_diff < -m_head_th || head_restored)
          {
            if(!redundancy_mitigation && (m_N_GenVam_red==0 || m_N_GenVam_red==m_N_GenVam_max_red)){
              if (m_T_next_dcc == -1 || now - lastVamGen >= m_T_next_dcc)
              {
                m_N_GenVam_red = 0;

                m_trigg_cond = HEADING_CHANGE;
                vam_error = generateAndEncodeVam ();
                if(vam_error==VAM_NO_ERROR)
                {
                  condition_verified = true;
                  m_head_sent++;
                } else {
                  std::cerr << "Cannot generate VAM. Error code: " << std::to_string(vam_error) << std::endl;
                }
              }
            } else{
              m_N_GenVam_red++;
              vamredmit_verified = true;
            }
          }	
        } else {
          currHead=(double)HeadingValue_unavailable;
          head_diff = 0;

          // Create the data for the log print
          data_head="[HEADING] HeadingUnavailable="+std::to_string((float)HeadingValue_unavailable)+" PrevHead="+std::to_string(m_prev_heading)+" CurrHead="+std::to_string(currHead)+" HeadDiff="+std::to_string(head_diff)+"\n";
        }
            
        /* 1b)
        * the distance between the current position of the originating ITS-S and
        * the position included in the VAM previously transmitted by the originating
        * ITS-S exceeds 4 m;
        */
        currPos=m_VRUdp->getPedPosition();

        // The VRU Data Provider returns either -DBL_MAX (initialization value) or the ETSI "unavailable" values when the current position is not available
        pos_avail = currPos.lat != -DBL_MAX && currPos.lon != -DBL_MAX && currPos.lat != Latitude_unavailable && currPos.lon != Longitude_unavailable;

        // The distance is computed only when the current position is available and the position included in the previous VAM was available,
        // since m_prev_pos stores the ETSI "unavailable" values (and not a real position) when that VAM was sent without a valid position
        pos_restored = pos_avail && (m_prev_pos.lat == Latitude_unavailable || m_prev_pos.lon == Longitude_unavailable);
        if(pos_avail && !pos_restored) {
          pos_diff = haversineDist(currPos.lat, currPos.lon, m_prev_pos.lat, m_prev_pos.lon); // Compute the position difference with the previous VAM sent
        } else {
          pos_diff = 0;
        }
        // Create the data for the log print
        data_pos="[DISTANCE] PrevLat="+std::to_string(m_prev_pos.lat)+" PrevLon="+std::to_string(m_prev_pos.lon)+" CurrLat="+(pos_avail ? std::to_string(currPos.lat) : "Unavailable")+" CurrLon="+(pos_avail ? std::to_string(currPos.lon) : "Unavailable")+" PosDiff="+std::to_string(pos_diff)+"\n";
            
        // A VAM is generated also when the position is available again after a VAM sent without a valid position
        if (!condition_verified && !vamredmit_verified && (pos_diff > m_pos_th || pos_diff < -m_pos_th || pos_restored)){
          if(!redundancy_mitigation && (m_N_GenVam_red==0 || m_N_GenVam_red==m_N_GenVam_max_red)){
            if (m_T_next_dcc == -1 || now - lastVamGen >= m_T_next_dcc)
            {
              m_N_GenVam_red = 0;

              m_trigg_cond = POSITION_CHANGE;
              vam_error = generateAndEncodeVam ();
              if(vam_error==VAM_NO_ERROR)
              {
                condition_verified = true;
                m_pos_sent++;
              } else {
                std::cerr << "Cannot generate VAM. Error code: " << std::to_string(vam_error) << std::endl;
              }
            }
          } else{
            m_N_GenVam_red++;
            vamredmit_verified = true;
          }
        }
          
        /* 1c)
        * The absolute difference between the current speed of the originating ITS-S
        * and the speed included in the VAM previously transmitted by the originating
        * ITS-S exceeds 0,5 m/s.
        */
        currSpeed=m_VRUdp->getPedSpeedValue();

        if(currSpeed != (double)SpeedValue_unavailable && currSpeed >= 0 && currSpeed <= 163.82) { // Check if the speed has an out of range value
          // The difference is computed only when the speed included in the previous VAM was available, since m_prev_speed
          // stores the ETSI "unavailable" value (and not a real speed) when that VAM was sent without a valid speed
          speed_restored = (m_prev_speed == SpeedValue_unavailable);
          speed_diff = speed_restored ? 0.0 : currSpeed - m_prev_speed;

              data_speed="[SPEED] SpeedUnavailable="+std::to_string((float)SpeedValue_unavailable)+" PrevSpeed="+std::to_string(m_prev_speed)+" CurrSpeed="+std::to_string(currSpeed)+" SpeedDiff="+std::to_string(speed_diff)+"\n";
          
          // A VAM is generated also when the speed is available again after a VAM sent without a valid speed
          if (!condition_verified && !vamredmit_verified && (speed_diff > m_speed_th || speed_diff < -m_speed_th || speed_restored))
          {
            if(!redundancy_mitigation && (m_N_GenVam_red==0 || m_N_GenVam_red==m_N_GenVam_max_red)){
              if (m_T_next_dcc == -1 || now - lastVamGen >= m_T_next_dcc)
              {
                m_N_GenVam_red = 0;

                m_trigg_cond = SPEED_CHANGE;
                vam_error = generateAndEncodeVam ();
                if(vam_error==VAM_NO_ERROR)
                {
                  condition_verified = true;
                  m_speed_sent++;
                } else {
                  std::cerr << "Cannot generate VAM. Error code: " << std::to_string(vam_error) << std::endl;
                }
              }
            } else{
              m_N_GenVam_red++;
              vamredmit_verified = true;
            }
          }
        } else{
              currSpeed=SpeedValue_unavailable;
              speed_diff = 0;

              // Create the data for the log print
              data_speed="[SPEED] SpeedUnavailable="+std::to_string((float)SpeedValue_unavailable)+" PrevSpeed="+std::to_string(m_prev_speed)+" CurrSpeed="+std::to_string(currSpeed)+" SpeedDiff="+std::to_string(speed_diff)+"\n";
        }
        
        // Computation of the longitudinal safe distance
        m_long_safe_d = abs(m_VRUdp->getPedSpeedValue ()*(T_GenVamMax_ms/1000));

        // Get the minimum distance of other vehicles/pedestrians from the current pedestrian
        m_min_dist = get_min_distance (m_LDM);
        
        /* 1d)
        * If the longitudinal distance between the originating ITS-S and the nearest pedestrian/vehicle
        * is smaller than v/t, where v is the current longitudinal speed of the originating ITS-S
        * and t is the maximum time interval between the generation of two consecutive VAMs, the lateral
        * distance smaller than 2 m and the vertical distance smaller than 5 m, a VAM must be transmitted
        */
        
        data_safed = "[SAFE DISTANCES] LongSafeDist="+std::to_string(m_long_safe_d)+" LatSafeDist="+std::to_string(m_lat_safe_d)+" VertSafeDist="+std::to_string(m_vert_safe_d)+" MinLongDistVeh="+printMinDist(m_min_dist[1].longitudinal)+" MinLatDistVeh="+printMinDist(m_min_dist[1].lateral)+" MinVertDistVeh="+printMinDist(m_min_dist[1].vertical)+" MinLongDistPed="+printMinDist(m_min_dist[0].longitudinal)+" MinLatDistPed="+printMinDist(m_min_dist[0].lateral)+" MinVertDistPed="+printMinDist(m_min_dist[0].vertical)+"\n";
        
        if (!condition_verified && m_min_dist[1].longitudinal < m_long_safe_d && m_min_dist[1].lateral < m_lat_safe_d && m_min_dist[1].vertical < m_vert_safe_d)
        {
          m_N_GenVam_red = 0;

          m_trigg_cond = SAFE_DISTANCES;
          m_min_dist[1].safe_dist = true;
          vam_error = generateAndEncodeVam ();
          if(vam_error==VAM_NO_ERROR)
          {
            condition_verified = true;
            vamredmit_verified = false;
            m_safedist_sent++;
          } else {
            std::cerr << "Cannot generate VAM. Error code: " << std::to_string(vam_error) << std::endl;
          }
        } else{
          if(!condition_verified && !vamredmit_verified && m_min_dist[0].longitudinal < m_long_safe_d && m_min_dist[0].lateral < m_lat_safe_d && m_min_dist[0].vertical < m_vert_safe_d)
          {
            if(!redundancy_mitigation && (m_N_GenVam_red==0 || m_N_GenVam_red==m_N_GenVam_max_red)){
              m_N_GenVam_red = 0;

              m_trigg_cond = SAFE_DISTANCES;
              m_min_dist[0].safe_dist = true;
              vam_error = generateAndEncodeVam ();
              if(vam_error==VAM_NO_ERROR)
              {
                condition_verified = true;
                m_safedist_sent++;
              } else {
                std::cerr << "Cannot generate VAM. Error code: " << std::to_string(vam_error) << std::endl;
              }
            } else{
              m_N_GenVam_red++;
              vamredmit_verified = true;
            }
          }
        }
          
        /* 2)
        * The time elapsed since the last VAM generation is equal to or greater than T_GenVam
        */
        now=computeTimestampUInt64()/NANO_TO_MILLI;
        time_difference=now-lastVamGen;
            
        // Create the data for the log print
        data_time="[TIME] Timestamp="+std::to_string(now)+" LastVAMSent="+std::to_string(lastVamGen)+" TimeThreshold="+std::to_string(m_T_GenVam_ms)+" TimeDiff="+std::to_string(time_difference)+" TimeNextVAM="+std::to_string(m_T_GenVam_ms - time_difference)+"\n";
            
        if(!condition_verified && !vamredmit_verified && (now-lastVamGen>=m_T_GenVam_ms))
        {
          if(!redundancy_mitigation && (m_N_GenVam_red==0 || m_N_GenVam_red==m_N_GenVam_max_red)){
            if (m_T_next_dcc == -1 || now - lastVamGen >= m_T_next_dcc)
            {
              m_N_GenVam_red = 0;

              m_trigg_cond = MAX_TIME_ELAPSED;
              vam_error = generateAndEncodeVam ();
              if(vam_error==VAM_NO_ERROR)
              {
                condition_verified = true;
                m_time_sent++;
              } else {
                std::cerr << "Cannot generate VAM. Error code: " << std::to_string(vam_error) << std::endl;
              }
            }
          } else{
            m_N_GenVam_red++;
            vamredmit_verified = true;
          }
        }
          
        // A VAM has been now transmitted
        // Therefore, the ITS-S which are now inside the safe distances are not "new" anymore and
        // can be stored inside m_safe_dist_reported, which is the set of ITS-S which have already been reported in a VAM
        if(condition_verified) {
          m_safe_dist_reported = m_safe_dist_inside;
        }

        // Create data for the log print in case of VAM redundancy mitigation
        data_vamredmit = "[REDUNDANCY MITIGATION] numSkipVAMsForRedMitMax="+std::to_string(m_N_GenVam_max_red)+" numSkipVAMsForRedMit="+std::to_string(m_N_GenVam_red)+" TimestampLastVAMGen="+std::to_string(lastVamGen)+" TimeIntervalSinceLastVAMGen="+std::to_string(time_difference)+"\n";
          
        goto_print:

        if(m_logfile_file!=nullptr){
          // Initializing
          long int time=duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count();

          std::string data="";
          std::string sent="false";

          std::string motivation;
          std::string joint;
          int numConditions=0;
          std::string num_VAMs_sent="";

          // Check the motivation of the VAM sent
          if (!m_force_20Hz_freq && !m_force_10Hz_freq)
          {
            if (!condition_verified && !vamredmit_verified) {
              motivation="none";
              num_VAMs_sent="unavailable";
            } else if(vamredmit_verified){
              motivation="VAM Redundancy Mitigation";
              num_VAMs_sent="unavailable";
            } else {
              data="[VAM] VAM sent\n";
              sent="true";

              // The VAMs generated because the heading, the position or the speed is available again are currently logged with the motivation
              // corresponding to the value that became available again: they can be recognized as their difference is zero and their previous value is "unavailable"
              if(head_diff > m_head_th || head_diff < -m_head_th || head_restored) {
                motivation="heading";
                joint=joint+"H";
                num_VAMs_sent=std::to_string(m_head_sent);
                numConditions++;
              }

              if(pos_diff > 4.0 || pos_diff < -4.0 || pos_restored) {
                motivation="position";
                joint=joint+"P";
                num_VAMs_sent=std::to_string(m_pos_sent);
                numConditions++;
              }

              if(speed_diff > 0.5 || speed_diff < -0.5 || speed_restored) {
                motivation="speed";
                joint=joint+"S";
                num_VAMs_sent=std::to_string(m_speed_sent);
                numConditions++;
              }
              
              // fprintf(stdout,"[TBR] (%.7lf<%.7lf && %.7lf<%.7lf && %.7lf<%.7lf) || (%.7lf<%.7lf && %.7lf<%.7lf && %.7lf<%.7lf)\n",
              //   m_min_dist[1].longitudinal,
              //   m_long_safe_d,
              //   m_min_dist[1].lateral,
              //   m_lat_safe_d,
              //   m_min_dist[1].vertical,
              //   m_vert_safe_d,
              //   m_min_dist[0].longitudinal,
              //   m_long_safe_d,
              //   m_min_dist[0].lateral,
              //   m_lat_safe_d,
              //   m_min_dist[0].vertical,
              //   m_vert_safe_d
              //   );

              if((m_min_dist[1].longitudinal < m_long_safe_d && m_min_dist[1].lateral < m_lat_safe_d && m_min_dist[1].vertical < m_vert_safe_d) || (m_min_dist[0].longitudinal < m_long_safe_d && m_min_dist[0].lateral < m_lat_safe_d && m_min_dist[0].vertical < m_vert_safe_d)){
                motivation="safe_distances";
                joint=joint+"D";
                num_VAMs_sent=std::to_string(m_safedist_sent);
                numConditions++;
              }

              if(abs(time_difference - m_T_GenVam_ms) <= 10 || (m_T_GenVam_ms - time_difference) <= 0 ) {
                motivation="time";
                joint=joint+"T";
                num_VAMs_sent=std::to_string(m_time_sent);
                numConditions++;
              }

              // When joint with a single other motivation, the joint motivation should not be considered
              if(numConditions>1) {
                motivation="joint("+joint+")";
                if(joint=="HT") {
                  motivation="heading";
                }
                if(joint=="PT") {
                  motivation="position";
                }
                if(joint=="ST") {
                  motivation="speed";
                }
                if(joint=="DT") {
                  motivation="safe_distances";
                }
              }

              if(condition_verified && strlen(motivation.c_str())==0) {
                motivation="numPkt";
              }
            }
          } else {
              data = "[VAM] VAM sent\n";
              sent = "true";

              motivation = "10/20Hz_forced";
              numConditions++;
          }

          // Create the data for the log print
          data+="[LOG] Timestamp="+std::to_string(time)+" VAMSent="+sent+" Motivation="+motivation+" NUMVAMsSent="+num_VAMs_sent+" HeadDiff="+std::to_string(head_diff)+" PosDiff="+std::to_string(pos_diff)+" SpeedDiff="+std::to_string(speed_diff)+" TimeDiff="+std::to_string(time_difference)+"\n";
          data=data+data_head+data_pos+data_speed+data_safed+data_time+data_vamredmit+"\n";

          // Print the data for the log
          fprintf(m_logfile_file,"%s", data.c_str());
        }
      }
    }  
  }
}

bool VRUBasicService::checkVamRedundancyMitigation(){
  bool redundancy_mitigation = false;
  int64_t now = computeTimestampUInt64 ()/NANO_TO_MILLI;
  std::vector<ldmmap::LDMMap::returnedVehicleData_t> selectedStations;

  VDPGPSClient::VRU_position_latlon_t ped_pos = m_VRUdp->getPedPosition ();
  double ped_speed = m_VRUdp->getPedSpeedValue ();
  double ped_heading = m_VRUdp->getPedHeadingValue ();
  ped_heading += (ped_heading>180.0) ? -360.0 : (ped_heading<-180.0) ? 360.0 : 0.0;

  if(now-lastVamGen < m_N_GenVam_max_red*5000) {
    m_LDM->rangeSelect (4,ped_pos.lat,ped_pos.lon,selectedStations);

    for(std::vector<ldmmap::LDMMap::returnedVehicleData_t>::iterator it = selectedStations.begin (); it!=selectedStations.end () && !redundancy_mitigation; ++it){
        // Skip the ego station
        if(it->vehData.stationID == m_station_id) {
            continue;
        }

        if((StationType_t)it->vehData.stationType == StationType_pedestrian) {
            double speed_diff = it->vehData.speed_ms - ped_speed;
            double near_VRU_heading = it->vehData.heading;
            near_VRU_heading += (near_VRU_heading>180.0) ? -360.0 : (near_VRU_heading<-180.0) ? 360.0 : 0.0;
            double heading_diff = near_VRU_heading - ped_heading;

            if((speed_diff < 0.5 && speed_diff > -0.5) && (heading_diff < 4 && heading_diff > -4)) {
                redundancy_mitigation = true;
                m_N_GenVam_max_red = (int16_t)std::round(((double)std::rand()/RAND_MAX)*8) + 2;
            }
        }
    }
  }

  return redundancy_mitigation;
}

VRUBasicService_error_t
VRUBasicService::generateAndEncodeVam(){
  VRUBasicService_error_t errval = VAM_NO_ERROR;
  VDPGPSClient::VAM_mandatory_data_t vam_mandatory_data;

  int64_t now;

  /* Collect data for mandatory containers */
  auto vam = asn1cpp::makeSeq(VAM);

  if(bool(vam)==false)
    {
      return VAM_ALLOC_ERROR;
    }

  /* Fill the header */
  asn1cpp::setField(vam->header.messageId, FIX_VAMID);
  asn1cpp::setField(vam->header.protocolVersion , 3);
  asn1cpp::setField(vam->header.stationId, m_station_id);

  /*
   * Compute the generationDeltaTime, computed as the time corresponding to the
   * time of the reference position in the VAM, considered as time of the VAM generation.
   * The value of the generationDeltaTime shall be wrapped to 65 536. This value shall be set as the
   * remainder of the corresponding value of TimestampIts divided by 65 536 as below:
   * generationDeltaTime = TimestampIts mod 65 536"
  */
  asn1cpp::setField(vam->vam.generationDeltaTime, compute_timestampIts () % 65536);

  /* Fill the basicContainer's station type */
  asn1cpp::setField(vam->vam.vamParameters.basicContainer.stationType, m_stationtype);

  vam_mandatory_data = m_VRUdp->getVAMMandatoryData();

  /* Fill the basicContainer */
  asn1cpp::setField(vam->vam.vamParameters.basicContainer.referencePosition.altitude.altitudeValue, vam_mandatory_data.altitude.getValue ());
  asn1cpp::setField(vam->vam.vamParameters.basicContainer.referencePosition.altitude.altitudeConfidence, vam_mandatory_data.altitude.getConfidence ());
  asn1cpp::setField(vam->vam.vamParameters.basicContainer.referencePosition.latitude, vam_mandatory_data.latitude);
  asn1cpp::setField(vam->vam.vamParameters.basicContainer.referencePosition.longitude, vam_mandatory_data.longitude);
  asn1cpp::setField(vam->vam.vamParameters.basicContainer.referencePosition.positionConfidenceEllipse.semiMajorAxisLength, vam_mandatory_data.posConfidenceEllipse.semiMajorConfidence);
  asn1cpp::setField(vam->vam.vamParameters.basicContainer.referencePosition.positionConfidenceEllipse.semiMinorAxisLength, vam_mandatory_data.posConfidenceEllipse.semiMinorConfidence);
  asn1cpp::setField(vam->vam.vamParameters.basicContainer.referencePosition.positionConfidenceEllipse.semiMajorAxisOrientation, vam_mandatory_data.posConfidenceEllipse.semiMajorOrientation);

  /* Fill the highFrequencyContainer */
  asn1cpp::setField(vam->vam.vamParameters.vruHighFrequencyContainer.heading.value, vam_mandatory_data.heading.getValue ());
  asn1cpp::setField(vam->vam.vamParameters.vruHighFrequencyContainer.heading.confidence, vam_mandatory_data.heading.getConfidence ());
  asn1cpp::setField(vam->vam.vamParameters.vruHighFrequencyContainer.speed.speedValue, vam_mandatory_data.speed.getValue ());
  asn1cpp::setField(vam->vam.vamParameters.vruHighFrequencyContainer.speed.speedConfidence, vam_mandatory_data.speed.getConfidence ());
  asn1cpp::setField(vam->vam.vamParameters.vruHighFrequencyContainer.longitudinalAcceleration.longitudinalAccelerationValue,
                    vam_mandatory_data.longAcceleration.getValue ());
  asn1cpp::setField(vam->vam.vamParameters.vruHighFrequencyContainer.longitudinalAcceleration.longitudinalAccelerationConfidence,
                    vam_mandatory_data.longAcceleration.getConfidence ());

  // Store all the "previous" values used in checkVamConditions()
  m_prev_pos = m_VRUdp->getPedPosition();
  m_prev_speed = m_VRUdp->getPedSpeedValue ();
  m_prev_heading = m_VRUdp->getPedHeadingValue ();

  // The previous position, speed and heading are stored as "unavailable" when the VAM has been sent without a valid value
  // (for instance, when no fix is available, or when the speed provided by the positioning device is out of range), since they cannot and
  // should not be compared with the next values
  // The same is done when the VRU Data Provider has just returned -DBL_MAX, which is the value it uses for the data that is not available
  if(vam_mandatory_data.latitude == Latitude_unavailable || vam_mandatory_data.longitude == Longitude_unavailable || m_prev_pos.lat == -DBL_MAX || m_prev_pos.lon == -DBL_MAX) {
    m_prev_pos.lat = Latitude_unavailable;
    m_prev_pos.lon = Longitude_unavailable;
  }
  if(vam_mandatory_data.speed.getValue() == SpeedValue_unavailable || m_prev_speed == -DBL_MAX) {
    m_prev_speed = SpeedValue_unavailable;
  }
  if(vam_mandatory_data.heading.getValue() == HeadingValue_unavailable || m_prev_heading == VRUDP_HEADING_UNAVAILABLE) {
    m_prev_heading = HeadingValue_unavailable;
  }

  /* VAM encoding */
  std::string encode_result = asn1cpp::uper::encode(vam);

  if(encode_result.size()<1)
  {
    std::cerr << "VAM encoding error." << std::endl;
    std::cerr << "Info: Lat: " << vam->vam.vamParameters.basicContainer.referencePosition.latitude
    << " Lon: " << vam->vam.vamParameters.basicContainer.referencePosition.longitude
    << " Heading: " << vam->vam.vamParameters.vruHighFrequencyContainer.heading.value 
    << " Speed: " << vam->vam.vamParameters.vruHighFrequencyContainer.speed.speedValue 
    << " Altitude: " << vam->vam.vamParameters.basicContainer.referencePosition.altitude.altitudeValue 
    << std::endl;
    return VAM_ASN1_UPER_ENC_ERROR;
  }

  BTPDataRequest_t dataRequest = {};
  dataRequest.BTPType = BTP_B; //!< BTP-B
  dataRequest.destPort = VA_PORT;
  dataRequest.destPInfo = 0;
  dataRequest.GNType = TSB;
  dataRequest.GNCommProfile = UNSPECIFIED;
  dataRequest.GNRepInt =0;
  dataRequest.GNMaxRepInt=0;
  dataRequest.GNMaxLife = 1;
  dataRequest.GNMaxHL = 1;
  dataRequest.GNTraClass = 0x02; // Store carry foward: no - Channel offload: no - Traffic Class ID: 2
  dataRequest.lenght = encode_result.size();
  // Create the packet and the BTP header
  packetBuffer pktbuf(encode_result.c_str(),static_cast<unsigned int>(encode_result.size()));
  dataRequest.data = pktbuf;
  std::tuple<GNDataConfirm_t, MessageId_t> status = m_btp->sendBTP(dataRequest, m_priority, MessageId_vam);
  GNDataConfirm_t dataConfirm = std::get<0>(status);
  MessageId_t message_id = std::get<1>(status);
  /* Update the VAM statistics */
  if(m_met_sup_ptr!=nullptr && dataConfirm == ACCEPTED) {
    if (message_id == MessageId_vam) m_vam_sent++;
    m_met_sup_ptr->signalSentPacket(message_id);
  }

  // Compute the time in which the VAM has been sent
  now = computeTimestampUInt64 ()/NANO_TO_MILLI;

  // Store the time elapsed since last VAM generation
  // long time_elapsed = -1;
  // if(lastVamGen == -1)
  //   time_elapsed = now;
  // else
  //   time_elapsed = now - lastVamGen;

  // Store the time in which the last VAM (i.e. this one) has been generated and successfully sent
  lastVamGen = now;

  return errval;
}

uint64_t VRUBasicService::terminateDissemination(){
  if(*m_terminateFlag==false) {
    *m_terminateFlag=true;
  }

  if(m_clockFd!=-1) {
    close(m_clockFd);
    m_clockFd=-1;
  }

  if(m_logfile_file!=nullptr) {
	  fclose(m_logfile_file);
    m_logfile_file=nullptr;
	}

  return m_vam_sent;
}

int64_t VRUBasicService::computeTimestampUInt64(){
  int64_t int_tstamp=0;

  struct timespec tv;

  clock_gettime (CLOCK_MONOTONIC, &tv);

  int_tstamp=tv.tv_sec*1e9+tv.tv_nsec;

  return int_tstamp;
}
