#include "utils.h"
#include <unistd.h>
#include <cmath>
#include <cstdarg>
#include <vehicleDataDef.h>
#include <cstring>
#include <netlink/netlink.h>
#include <netlink/genl/genl.h>
#include <netlink/genl/ctrl.h>
#include <linux/nl80211.h>
#include <iostream>
#include <net/if.h>
#include <netlink/msg.h>
#include <netlink/attr.h>
#include <sstream>
#include <iomanip>

// Epoch time at 2004-01-01 (in ms)
#define TIME_SHIFT_MILLI 1072915200000

// UTC epoch time at 2004-01-01 00:00:00 (in ms)
#define ITS_EPOCH_TIME_MILLI TIME_SHIFT_MILLI // Equal to the TIME_SHIFT_MILLI; can be updated to a different value for future CPM versions, if needed

// Size of the popen iw buffer, to read the RSSI given a MAC address
// This is currently a bit oversized -> need to define a "more tight" size in the near future
#define POPEN_IW_BUFF_SIZE 2000

std::unordered_map<std::string, float> currentRssiUtils;

std::mutex rssiMutex;

uint64_t get_timestamp_us(void) {
	time_t seconds;
	uint64_t microseconds;
	struct timespec now;

	if(clock_gettime(CLOCK_MONOTONIC, &now) == -1) {
		perror("Cannot get the current microseconds monotonic timestamp");
		return -1;
	}

	seconds=now.tv_sec;
	microseconds=round(now.tv_nsec/1e3);

	// milliseconds, due to the rounding operation, shall not exceed 999999
	if(microseconds > 999999) {
		seconds++;
		microseconds=0;
	}

	return seconds*1000000+microseconds;
}

uint64_t get_timestamp_us_realtime(void) {
    time_t seconds;
    uint64_t microseconds;
    struct timespec now;

    if(clock_gettime(CLOCK_REALTIME, &now) == -1) {
        perror("Cannot get the current microseconds UTC timestamp");
        return -1;
    }

    seconds=now.tv_sec;
    microseconds=round(now.tv_nsec/1e3);

    // milliseconds, due to the rounding operation, shall not exceed 999999
    if(microseconds > 999999) {
        seconds++;
        microseconds=0;
    }

    return seconds*1000000+microseconds;
}

uint64_t get_timestamp_ns(void) {
	struct timespec now;

	if(clock_gettime(CLOCK_MONOTONIC, &now) == -1) {
		perror("Cannot get the current nanosecond UTC timestamp");
		return -1;
	}

	return now.tv_sec*1000000000+now.tv_nsec;
}

uint64_t get_timestamp_ms_gn(void) {
	time_t seconds;
	uint64_t microseconds;
	struct timespec now;

	if(clock_gettime(CLOCK_TAI, &now) == -1) {
		perror("Cannot get the current microseconds TAI timestamp");
		return -1;
	}

	seconds=now.tv_sec;
	microseconds=round(now.tv_nsec/1e3);

	// milliseconds, due to the rounding operation, shall not exceed 999999
	if(microseconds > 999999) {
		seconds++;
		microseconds=0;
	}

	return (static_cast<uint64_t>(floor((seconds*1000000+microseconds)/1000.0))-TIME_SHIFT_MILLI)%4294967296;
}

uint64_t get_timestamp_ms_cpm(void) {
    time_t seconds;
    uint64_t microseconds;
    struct timespec now;

    if(clock_gettime(CLOCK_TAI, &now) == -1) {
        perror("Cannot get the current microseconds TAI timestamp");
        return -1;
    }

    seconds=now.tv_sec;
    microseconds=round(now.tv_nsec/1e3);

    // milliseconds, due to the rounding operation, shall not exceed 999999
    if(microseconds > 999999) {
        seconds++;
        microseconds=0;
    }

    return (static_cast<uint64_t>(floor((seconds*1000000+microseconds)/1000.0))-ITS_EPOCH_TIME_MILLI)%4398046511103;
}

uint64_t get_timestamp_ms_cam(void) {
	return (static_cast<uint64_t>(floor(get_timestamp_us()/1000.0))-TIME_SHIFT_MILLI)%65536;
}

int timer_fd_create(struct pollfd &pollfd,int &clockFd,uint64_t time_us) {
	struct itimerspec new_value;
	time_t sec;
	long nanosec;

	// Create monotonic (increasing) timer
	clockFd=timerfd_create(CLOCK_MONOTONIC,0);
	if(clockFd==-1) {
		return -1;
	}

	// Convert time, in us, to seconds and nanoseconds
	sec=(time_t) ((time_us)/1000000);
	nanosec=1000*time_us-sec*1000000000;
	new_value.it_value.tv_nsec=nanosec;
	new_value.it_value.tv_sec=sec;
	new_value.it_interval.tv_nsec=nanosec;
	new_value.it_interval.tv_sec=sec;

	// Fill pollfd structure
	pollfd.fd=clockFd;
	pollfd.revents=0;
	pollfd.events=POLLIN;

	// Start timer
	if(timerfd_settime(clockFd,0,&new_value,NULL)==-1) {
		close(clockFd);
		return -2;
	}

	return 0;
}

std::string exteriorLights_bit_to_string(uint8_t extLights) {
	std::string extLightsStr="";
	const char *bitnames[]={"lowBeamHeadlightsOn", "highBeamHeadlightsOn", "leftTurnSignalOn", 
							"rightTurnSignalOn", "daytimeRunningLightsOn", "reverseLightOn", 
							"fogLightOn", "parkingLightsOn"};

	for(int i=0;i<8;i++) {
		if(extLights & (1 << (7 - i))) {
			if(extLightsStr.length()!=0) {
				extLightsStr += ",";
			}
			extLightsStr += bitnames[i];
		}
	}

	if(extLightsStr=="") {
		extLightsStr="off";
	}

	return extLightsStr;
}


bool doublecomp(double d1, double d2, double eps) {
	return std::abs(d1-d2) < eps;
}

int logfprintf(FILE *stream,std::string modulename,const char *format,...) {
	va_list arg;
	int retval;

	std::time_t now = std::time(nullptr);

	va_start(arg,format);
	fprintf(stream,"[LOG - %s] (%.24s) ",modulename.c_str(),std::ctime(&now));
	retval=vfprintf(stream,format,arg);
	va_end(arg);

	return retval;
}

nl_sock_info_t open_nl_socket(std::string interface_name) {
    nl_sock_info_t nl_sock_info;

    // Allocate a new netlink socket (that should be freed up later)
    nl_sock_info.nl_sock = nl_socket_alloc();

    // If the socket allocation failed, do not perform any further step,
    // and return a structure with a flag indicating the socket is invalid and shall not be used
    if (!nl_sock_info.nl_sock) {
        std::cerr << "[WARN] Failed to allocate netlink socket for RSSI retrieval!" << std::endl;
        nl_sock_info.sock_valid=false;
        return nl_sock_info;
    }

    // Connect to the generic netlink socket
    // Optionally, the socket buffer size can be set with:
    // nl_socket_set_buffer_size(nl_sock_info.nl_sock,<rx buf size>,<tx buf size>);
    // Here, however, it is not necessary
    if (genl_connect(nl_sock_info.nl_sock)) {
        std::cerr << "[WARN] Failed to connect to generic netlink for RSSI retrieval!" << std::endl;
        nl_socket_free(nl_sock_info.nl_sock);
        nl_sock_info.sock_valid=false;
        return nl_sock_info;
    }

    // Resolve the family name "nl80211" to the corresponding kernel ID
    nl_sock_info.nl80211_id = genl_ctrl_resolve(nl_sock_info.nl_sock,"nl80211");
    if (nl_sock_info.nl80211_id < 0) {
        std::cerr << "[WARN] No nl80211 interface found!" << std::endl;
        nl_socket_free(nl_sock_info.nl_sock);
        nl_sock_info.sock_valid=false;
        return nl_sock_info;
    }

    // Retrieve the interface index for the given network interface name
    nl_sock_info.ifindex=if_nametoindex(interface_name.c_str());
    if (nl_sock_info.ifindex == 0) {
        std::cerr << "[WARN] Cannot get ifindex for interface " << interface_name << ". No RSSI retrieval will occur." << std::endl;
        nl_socket_free(nl_sock_info.nl_sock);
        nl_sock_info.sock_valid=false;

        return nl_sock_info;
    }

    // If we reach this point, everything went well with the creation of the Netlink socket
    nl_sock_info.sock_valid=true;

    return nl_sock_info;
}

void free_nl_socket(nl_sock_info_t nl_sock_info) {
    // Free the Netlink socket, if a nl_sock_info_t structure pointing to a valid socket is passed
    if(nl_sock_info.sock_valid) {
        nl_socket_free(nl_sock_info.nl_sock);
        // Now the socket is no more valid and shall no more be used
        nl_sock_info.sock_valid=false;
    }
}

double get_rssi_from_netlink(uint8_t macaddr[6],nl_sock_info_t nl_sock_info) {
    // Structure to store the Netlink callback arguments
    struct nl_cb_args {
        int signal_lv; // Retrieved RSSI
        uint8_t macaddr[6]; // Target MAC address (only the RSSI of the device with this MAC will be retrieved)
    } nl_cb_args;

    // Set the default RSSI value to "RSSI_UNAVAILABLE" and the macaddr field to the one of interest, passed as first argument
    nl_cb_args.signal_lv=RSSI_UNAVAILABLE;
    std::copy(macaddr,macaddr+6,nl_cb_args.macaddr);

    // Avoid doing any operation and leave the RSSI as "RSSI_UNAVAILABLE" if the Netlink socket passed as second argument
    // is not valid or could not be opened
    if(!nl_sock_info.sock_valid || nl_sock_info.ifindex==0) {
        return nl_cb_args.signal_lv;
    }

    char buf[18];
    std::snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
                  macaddr[0], macaddr[1], macaddr[2],
                  macaddr[3], macaddr[4], macaddr[5]);

    std::string macaddr_str = std::string(buf);

    // Allocate a new netlink message
    struct nl_msg *nl_msg=nlmsg_alloc();

    // If allocation is not successful, leave the RSSI as "RSSI_UNAVAILABLE" and do not perform any further operation
    // If it is successful, prepare a netlink message to request station information with genlmsg_put() and nla_put_u32()
    if(nl_msg) {
        // We set here:
        // 1. Pointer to the Netlink message buffer
        // 2.3. A port ID and sequence number that are managed automatically
        // 4. The Netlink family ID (nl80211), as we want to retrieve information about a wireless 802.11 device
        // 5. Length of user headers (there are no additional user headers here)
        // 6. Additional Netlink message flags (NLM_F_DUMP is used to request a list of all devices)
        // 7. The Netlink command: NL80211_CMD_GET_STATION gets station attributes for stations identified by
        //    NL80211_ATTR_MAC on the interface identified by NL80211_ATTR_IFINDEX; as we use here NLM_F_DUMP,
        //    in theory we do not need to specify a MAC and add the attribute NL80211_ATTR_MAC
        // 8. The interface version, set here to the default value of 0
        genlmsg_put(nl_msg,NL_AUTO_PORT,NL_AUTO_SEQ,nl_sock_info.nl80211_id,0,NLM_F_DUMP,NL80211_CMD_GET_STATION,0);
        // Add a 32-bit integer attribute to netlink message, i.e., the ifindex of the target interface, as required by NL80211_CMD_GET_STATION
        nla_put_u32(nl_msg,NL80211_ATTR_IFINDEX,nl_sock_info.ifindex);

        // Set a custom callback handler (NL_CB_CUSTOM) to process the response from the kernel, when a valid message is received (NL_CB_VALID)
        // Instead of defining a callback and passing the pointer to the callback as fourth argument, we define it as a lambda without any capture
        // Pass as arguments a pointer to the nl_cb_args structure (casted to void * as required by nl_socket_modify_cb())
        nl_socket_modify_cb(nl_sock_info.nl_sock,NL_CB_VALID,NL_CB_CUSTOM,
            [] (struct nl_msg *msg, void *arg) -> int {
                // Get the arguments casting again to struct nl_cb_args * from void *
                struct nl_cb_args *nl_cb_args_ptr = static_cast<struct nl_cb_args *>(arg);

                // Extract the header and attributes from the netlink message
                struct nlattr *attrs[NL80211_ATTR_MAX + 1];
                // nlmsg_hdr() returns the actual netlink message casted to the type of the netlink message header
                // nlmsg_data() returns a pointer to the payload of the netlink message given the message header
                struct genlmsghdr *gnlh = (struct genlmsghdr *) nlmsg_data(nlmsg_hdr(msg));
                // NL80211_ATTR_MAX: highest attribute number currently defined
                // This function Iterates over the stream of attributes received via Netlink and stores a pointer to each
                // attribute in the index array specified as first argument (attrs) using the attribute type as index to the array
                // genlmsg_attrdata() returns a pointer to the message attributes, while genlmsg_attrlen() returns the length of message attributes
                // The second argument of both functions is the length of user headers, that are not present here
                // With genlmsg_attrdata(gnlh, 0) we get therefore the head of the head of the attribute stream, and with
                // genlmsg_attrlen(gnlh, 0) the length of the attribute stream
                // The last argument is a possible policy for validating the attributes, that is not set here
                // Tip about nla_parse: attributes with a type greater than the maximum type specified will be silently
                // ignored in order to maintain backwards compatibility
                nla_parse(attrs,NL80211_ATTR_MAX,genlmsg_attrdata(gnlh, 0), genlmsg_attrlen(gnlh, 0), nullptr);

                // Check if the MAC attribute is available; if not, no RSSI will be retrieved
                if(attrs[NL80211_ATTR_MAC]) {
                    // Skip the RSSI retrieval if the RSSI is not the one of interest, passed as "macaddr"
                    uint8_t *rssi_mac = static_cast<uint8_t *>(nla_data(attrs[NL80211_ATTR_MAC]));

                    char mac_str[18];
                    char rssi_mac_str[18];
                    // Convert the target MAC and the received MAC to strings, both with uppercase hex digits
                    // (using uppercase hex in both MAC address is needed for the comparison)
                    std::snprintf(mac_str,18,"%02X:%02X:%02X:%02X:%02X:%02X",
                                  nl_cb_args_ptr->macaddr[0],
                                  nl_cb_args_ptr->macaddr[1],
                                  nl_cb_args_ptr->macaddr[2],
                                  nl_cb_args_ptr->macaddr[3],
                                  nl_cb_args_ptr->macaddr[4],
                                  nl_cb_args_ptr->macaddr[5]);

                    std::snprintf(rssi_mac_str,18,"%02X:%02X:%02X:%02X:%02X:%02X",
                                    rssi_mac[0],
                                    rssi_mac[1],
                                    rssi_mac[2],
                                    rssi_mac[3],
                                    rssi_mac[4],
                                    rssi_mac[5]);

                    if(std::string(rssi_mac_str)!=std::string(mac_str)) {
                        return NL_SKIP;
                    }
                } else {
                    // Skip the RSSI retrieval if the MAC address of the remote device cannot be retrieved with nl80211
                    return NL_SKIP;
                }

                // Retrieve the signal level (RSSI), checking if the station information attribute is present
                if(attrs[NL80211_ATTR_STA_INFO]) {
                    // Get the nested attributes using again nla_parse()
                    // NL80211_STA_INFO_MAX: highest possible station information attribute
                    struct nlattr *sinfo[NL80211_STA_INFO_MAX + 1];

                    // Here we use nla_data to get a pointer to the actual data of the (nested) attribute stream
                    // Since the data inside struct nlattr is stored after the attribute header, we use nla_data() to get a pointer to the actual data
                    nla_parse(sinfo,NL80211_STA_INFO_MAX,(struct nlattr *) nla_data(attrs[NL80211_ATTR_STA_INFO]),nla_len(attrs[NL80211_ATTR_STA_INFO]),nullptr);

                    if(sinfo[NL80211_STA_INFO_SIGNAL]) {
                        // We get here some bytes that represent an 8-bit signed integer: we therefore need to convert the result of nla_get_u8() to int8_t
                        nl_cb_args_ptr->signal_lv = static_cast<int>(static_cast<int8_t>(nla_get_u8(sinfo[NL80211_STA_INFO_SIGNAL])));
                    }
                }
                return NL_SKIP;
            },
            static_cast<void *>(&nl_cb_args));

        // Finalize and send the netlink message to the kernel
        nl_send_auto_complete(nl_sock_info.nl_sock, nl_msg);

        // Receive the response from the ntlink socket using the callback handler in nl_sock, as previously set
        // As per official documentation, nl_recvmsgs_default() will call nl_recvmsgs()
        // nl_recvmsgs() repeatedly calls nl_recv() and parses the received data as netlink messages;
        // it stops reading if one of the callbacks returns NL_STOP or nl_recv() returns either 0 or a negative error code.
        nl_recvmsgs_default(nl_sock_info.nl_sock);
    }

    // Return the RSSI value
    return static_cast<double>(nl_cb_args.signal_lv);
}

std::unordered_map<std::string,double> get_all_rssi_from_netlink(nl_sock_info_t nl_sock_info) {
    std::unordered_map<std::string,double> rssi_map{}; // Retrieved RSSI map (key = STA MAC, value = RSSI)

    // Avoid doing any operation and return an empty map if the Netlink socket passed as second argument
    // is not valid or could not be opened
    if(!nl_sock_info.sock_valid || nl_sock_info.ifindex==0) {
        return rssi_map;
    }

    // Allocate a new netlink message
    struct nl_msg *nl_msg=nlmsg_alloc();

    // If allocation is not successful, leave the map as empty and do not perform any further operation
    // If it is successful, prepare a netlink message to request station information with genlmsg_put() and nla_put_u32()
    if(nl_msg) {
        genlmsg_put(nl_msg,NL_AUTO_PORT,NL_AUTO_SEQ,nl_sock_info.nl80211_id,0,NLM_F_DUMP,NL80211_CMD_GET_STATION,0);
        nla_put_u32(nl_msg,NL80211_ATTR_IFINDEX,nl_sock_info.ifindex);

        // Set a custom callback handler (NL_CB_CUSTOM) to process the response from the kernel, when a valid message is received (NL_CB_VALID)
        // Instead of defining a callback and passing the pointer to the callback as fourth argument, we define it as a lambda without any capture
        // Pass as arguments a pointer to the rssi_map
        nl_socket_modify_cb(nl_sock_info.nl_sock,NL_CB_VALID,NL_CB_CUSTOM,
                            [] (struct nl_msg *msg, void *arg) -> int {
                                // Get the arguments casting again to struct nl_cb_args * from void *
                                auto *rssi_map_ptr= static_cast<std::unordered_map<std::string,double> *>(arg);

                                // Extract the header and attributes from the netlink message
                                struct nlattr *attrs[NL80211_ATTR_MAX + 1];
                                // nlmsg_hdr() returns the actual netlink message casted to the type of the netlink message header
                                // nlmsg_data() returns a pointer to the payload of the netlink message given the message header
                                struct genlmsghdr *gnlh = (struct genlmsghdr *) nlmsg_data(nlmsg_hdr(msg));

                                // This function Iterates over the stream of attributes received via Netlink and stores a pointer to each
                                // attribute in the index array specified as first argument (attrs) using the attribute type as index to the array
                                // genlmsg_attrdata() returns a pointer to the message attributes, while genlmsg_attrlen() returns the length of message attributes
                                // The second argument of both functions is the length of user headers, that are not present here
                                // With genlmsg_attrdata(gnlh, 0) we get therefore the head of the head of the attribute stream, and with
                                // genlmsg_attrlen(gnlh, 0) the length of the attribute stream
                                // The last argument is a possible policy for validating the attributes, that is not set here
                                // Tip about nla_parse: attributes with a type greater than the maximum type specified will be silently
                                // ignored in order to maintain backwards compatibility
                                nla_parse(attrs,NL80211_ATTR_MAX,genlmsg_attrdata(gnlh, 0), genlmsg_attrlen(gnlh, 0), nullptr);

                                // Check if the MAC and signal level (RSSI) attributes are available
                                if(attrs[NL80211_ATTR_STA_INFO] && attrs[NL80211_ATTR_MAC]) {
                                    // Try to get the current RSSI
                                    struct nlattr *sinfo[NL80211_STA_INFO_MAX + 1];
                                    nla_parse(sinfo,NL80211_STA_INFO_MAX,(struct nlattr *) nla_data(attrs[NL80211_ATTR_STA_INFO]),nla_len(attrs[NL80211_ATTR_STA_INFO]),nullptr);

                                    if(sinfo[NL80211_STA_INFO_SIGNAL]) {
                                        // We get here some bytes that represent an 8-bit signed integer: we therefore need to convert the result of nla_get_u8() to int8_t
                                        // If we can get the RSSI, get the current MAC address
                                        uint8_t *rssi_mac = static_cast<uint8_t *>(nla_data(attrs[NL80211_ATTR_MAC]));

                                        // Convert MAC to string
                                        char rssi_mac_chars[18];
                                        std::snprintf(rssi_mac_chars,18,"%02X:%02X:%02X:%02X:%02X:%02X",
                                                      rssi_mac[0],
                                                      rssi_mac[1],
                                                      rssi_mac[2],
                                                      rssi_mac[3],
                                                      rssi_mac[4],
                                                      rssi_mac[5]);
                                        std::string rssi_mac_string(rssi_mac_chars);

                                        int rssi = static_cast<int>(static_cast<int8_t>(nla_get_u8(sinfo[NL80211_STA_INFO_SIGNAL])));

                                        // Store the current MAC:RSSI into the rssi_map
                                        (*rssi_map_ptr)[rssi_mac_string] = rssi;
                                    }
                                }
                                return NL_SKIP;
                            },
                            static_cast<void *>(&rssi_map));

        // Finalize and send the netlink message to the kernel
        nl_send_auto_complete(nl_sock_info.nl_sock, nl_msg);

        // Receive the response from the ntlink socket using the callback handler in nl_sock, as previously set
        // As per official documentation, nl_recvmsgs_default() will call nl_recvmsgs()
        // nl_recvmsgs() repeatedly calls nl_recv() and parses the received data as netlink messages;
        // it stops reading if one of the callbacks returns NL_STOP or nl_recv() returns either 0 or a negative error code.
        nl_recvmsgs_default(nl_sock_info.nl_sock);
    }

    // Return the rssi_map
    return rssi_map;
}

double get_rssi_from_iw(uint8_t macaddr[6],std::string interface_name) {
	// ioctl() does not seem to work for some drivers, which are instead using nl80211
	// The following code is a "quick and dirty" way of getting the RSSI, leveraging popen and calling the iw tool
	// If you want to use nl80211, use instead the get_rssi_from_netlink() function
	// struct iw_statistics wifistats;
	// struct iwreq wifireq;
	// strncpy(wifireq.ifr_name,options_string_pop(m_opts_ptr->udp_interface),IFNAMSIZ);
	// wifireq.u.data.pointer=&wifistats;
	// wifireq.u.data.length = sizeof(wifistats);

	// if(ioctl(m_raw_rx_sock,SIOCGIWSTATS,&wifireq) == -1 || !(wifistats.qual.updated & IW_QUAL_DBM)) {
	// 	vehdata.rssi_dBm=RSSI_UNAVAILABLE;
	// } else {
	// 	vehdata.rssi_dBm=wifistats.qual.level;
	// }
	double signal_lv;
	char popen_iw_buff[POPEN_IW_BUFF_SIZE];

    // This code requires stdbuf to be installed
	std::string ssh_command = "stdbuf -o L iw dev " + interface_name + " station dump | stdbuf -o L grep -E \"signal:|Station\" | tr -d '\t' | tr -s ' '";
		FILE *ssh = popen(ssh_command.c_str(),"r");

		signal_lv=RSSI_UNAVAILABLE;
		
		while(ssh!=nullptr && fgets(popen_iw_buff,POPEN_IW_BUFF_SIZE,ssh)!=NULL) {
			char* pch=nullptr;
			pch=strtok(popen_iw_buff," ,");
			if(strstr(pch,"Station")) {
				char mac[18];
				std::snprintf(mac,18,"%02X:%02X:%02X:%02X:%02X:%02X",
					macaddr[0],
					macaddr[1],
					macaddr[2],
					macaddr[3],
					macaddr[4],
					macaddr[5]);

				pch=strtok(NULL," ,");
				
				if(std::string(pch)!=std::string(mac)) {
					// Skip the RSSI/"signal:" line if the MAC is not the one of interest
					pch=strtok(NULL," ,");
				}
			} else if(strstr(pch,"signal:")) {
				pch=strtok(NULL," ,");

				// This is the desired RSSI/"signal" value
				signal_lv=strtod(pch,nullptr);
				
				break;
			}
		}

		return signal_lv;
}

void setNewTxPower(double txPower, std::string dissemination_interface)
{
    int mbm = static_cast<int> (txPower * 100);

    nl_sock_info_t nl_sock_info = open_nl_socket(dissemination_interface);

    struct nl_msg *nl_msg = nlmsg_alloc();

    // genlmsg_put(nl_msg,NL_AUTO_PORT,NL_AUTO_SEQ,nl_sock_info.nl80211_id,0,NLM_F_DUMP | NLM_F_REQUEST,NL80211_ATTR_WIPHY_TX_POWER_SETTING,0);
    genlmsg_put(nl_msg, NL_AUTO_PORT, NL_AUTO_SEQ, nl_sock_info.nl80211_id, 0, NLM_F_REQUEST, NL80211_CMD_SET_WIPHY, 0);

    enum nl80211_tx_power_setting type = NL80211_TX_POWER_FIXED;

	nla_put_u32(nl_msg, NL80211_ATTR_WIPHY_TX_POWER_SETTING, type);
    nla_put_u32(nl_msg, NL80211_ATTR_WIPHY_TX_POWER_LEVEL, mbm);
    nla_put_u32(nl_msg, NL80211_ATTR_IFINDEX, nl_sock_info.ifindex);

    // std::cout << txPower << " " << dissemination_interface << std::endl;

    // nla_put_u32(nl_msg, NL80211_ATTR_WIPHY_TX_POWER_LEVEL, mbm);

    int err = nl_send_auto_complete(nl_sock_info.nl_sock, nl_msg);

    if (err < 0)
    {
        std::cerr << "Failed to send message" << std::endl;
    }

    err = nl_recvmsgs_default(nl_sock_info.nl_sock);

    if (err < 0)
    {
        std::cerr << "Failed to receive response" << std::endl;
    }

    free_nl_socket(nl_sock_info);
}

std::unordered_map<std::string,float> get_current_rssi()
{
    try
    {
        std::lock_guard<std::mutex> lock(rssiMutex);
        return currentRssiUtils;
    }
    catch(const std::exception& e)
    {
        std::cerr << e.what() << '\n';
    }

	return {};
}

uint32_t getTxPower()
{
    // TODO: enhancement with netlink
    return 24;
}

std::string doubleToString(double value, int precision) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(precision) << value;
    return oss.str();
}

// ---- TIP (Trajectory Interception Probability) geometry helpers ----
#include <algorithm>
#include <limits>
#include <vector>

static void tip_unit(const tip_actor_t &a, double &ux, double &uy) {
    ux = sin(a.heading*M_PI/180.0);
    uy = cos(a.heading*M_PI/180.0);
}

std::pair<double,double> tip_ttc_stc(const tip_actor_t &e, const tip_actor_t &o) {
    double eux, euy, oux, ouy;
    tip_unit(e, eux, euy); tip_unit(o, oux, ouy);
    const double dx = e.x - o.x, dy = e.y - o.y, dist = hypot(dx, dy);
    const double dvx = e.speed*eux - o.speed*oux, dvy = e.speed*euy - o.speed*ouy;
    const double closing = dist > 0 ? (dx*dvx + dy*dvy)/dist : 0.0;
    if (closing >= 0) return {-1.0, -1.0};
    const double ttc = dist/-closing;
    return {ttc, hypot(dx + dvx*ttc, dy + dvy*ttc)};
}

double tip_cpa(const tip_actor_t &e, const tip_actor_t &o, double horizon, const double s[7]) {
    double eux, euy, oux, ouy;
    tip_unit(e, eux, euy); tip_unit(o, oux, ouy);
    auto back = [](const tip_actor_t &a) { return a.vehicle ? a.length/2 : 0.0; }; // from the reference point to the centre
    const double rx = (o.x - back(o)*oux) - (e.x - back(e)*eux), ry = (o.y - back(o)*ouy) - (e.y - back(e)*euy);
    const double vx = o.speed*oux - e.speed*eux, vy = o.speed*ouy - e.speed*euy, v2 = vx*vx + vy*vy;
    // Time and miss vector at the closest approach; diverging pairs use the present state
    const double t = v2 > 1e-9 ? std::max(0.0, -(rx*vx + ry*vy)/v2) : 0.0;
    if (t > horizon) return 0.0;
    const double mx = rx + vx*t, my = ry + vy*t, d = hypot(mx, my);
    const double nx = d > 1e-9 ? mx/d : 1.0, ny = d > 1e-9 ? my/d : 0.0;
    auto al = [&](double ux, double uy) { return fabs(ux*nx + uy*ny); };
    auto ac = [&](double ux, double uy) { return fabs(-uy*nx + ux*ny); };
    // Half-extent of a body along the miss direction, and its per-second position variance along the same direction
    auto ext = [&](const tip_actor_t &a, double ux, double uy) { return a.length/2*al(ux,uy) + a.width/2*ac(ux,uy); };
    auto var = [&](const tip_actor_t &a, double ux, double uy) {
        const double ss = a.vehicle ? s[3] : s[1], sh = (a.vehicle ? s[4] : s[2])*M_PI/180.0;
        return pow(ss*al(ux,uy), 2) + pow(a.speed*sh*ac(ux,uy), 2);
    };
    const double R = ext(e,eux,euy) + ext(o,oux,ouy), V = t*t*(var(e,eux,euy) + var(o,oux,ouy));
    auto inside = [&](double sd) { return 0.5*(erf((R-d)/(M_SQRT2*sd)) + erf((R+d)/(M_SQRT2*sd))); };
    // Two-component uncertainty: the stations keep their course (core) or manoeuvre (tail)
    return (1 - s[6])*inside(sqrt(s[0]*s[0] + V)) + s[6]*inside(sqrt(s[0]*s[0] + s[5]*s[5]*V));
}

// ---- Risk time of the sigmoid TIP model (Xhoxhi & Wolff, VNC 2024, Eqs. (1)-(4)) ----
// The risk area of a station is the area it may cover within the time horizon: a rectangle along the heading for vehicles
// and for stations that stand still, a circular sector (half-angle phi) plus the present body for moving VRUs.
// The risk time is the earliest time at which both stations can be inside the overlap of their risk areas.
// Only convex polygons are used (vertices in counter-clockwise order), so that no external geometry library is needed.
namespace
{
struct RiskPoint { double x, y; };
typedef std::vector<RiskPoint> RiskPolygon;

struct RiskActor
{
  RiskPoint rear;
  double ux, uy, speed, length, width;
  bool vehicle;
};

// > 0 if p is on the left of the line from a to b, < 0 if it is on the right
double riskCross(const RiskPoint& a, const RiskPoint& b, const RiskPoint& p)
{
  return (b.x-a.x)*(p.y-a.y) - (b.y-a.y)*(p.x-a.x);
}

RiskPolygon riskFootprint(const RiskActor& a, double travel = 0.0)
{
  RiskPolygon p;
  const double along[4] = {0.0, a.length + travel, a.length + travel, 0.0};
  const double side[4] = {-a.width/2, -a.width/2, a.width/2, a.width/2};
  for (int i = 0; i < 4; i++)
    p.push_back({a.rear.x + along[i]*a.ux - side[i]*a.uy, a.rear.y + along[i]*a.uy + side[i]*a.ux});
  return p;
}

// The risk area, as one or two convex pieces (the two pieces of a moving VRU always overlap each other)
std::vector<RiskPolygon> riskRegion(const RiskActor& a, double horizon, double phi)
{
  if (a.vehicle || a.speed == 0.0)
    return {riskFootprint(a, a.speed*horizon)};
  RiskPolygon sector{a.rear};
  // One-degree chords bound the angular discretization; the sector is convex as long as phi < 90 degrees
  const int steps = std::max(2, static_cast<int>(std::ceil(2*phi)));
  const double radius = a.length + a.speed*horizon;
  const double heading = std::atan2(a.uy, a.ux);
  for (int i = 0; i <= steps; ++i)
    {
      const double angle = heading + (-phi + 2*phi*i/steps)*M_PI/180.0;
      sector.push_back({a.rear.x + radius*std::cos(angle), a.rear.y + radius*std::sin(angle)});
    }
  return {sector, riskFootprint(a)};
}

// Overlap of two convex polygons (Sutherland-Hodgman clipping); empty if they do not overlap.
// The border counts as inside, so that a contact in a point or along an edge is kept too.
RiskPolygon riskClip(RiskPolygon out, const RiskPolygon& clip)
{
  for (size_t i = 0; i < clip.size() && !out.empty(); i++)
    {
      const RiskPoint &a = clip[i], &b = clip[(i+1)%clip.size()];
      RiskPolygon in;
      in.swap(out);
      for (size_t k = 0; k < in.size(); k++)
        {
          const RiskPoint &p = in[k], &q = in[(k+1)%in.size()];
          const double dp = riskCross(a, b, p), dq = riskCross(a, b, q);
          const bool p_inside = dp >= -1e-12, q_inside = dq >= -1e-12;
          if (p_inside) out.push_back(p);
          if (p_inside != q_inside)
            {
              const double t = dp/(dp-dq);
              out.push_back({p.x + t*(q.x-p.x), p.y + t*(q.y-p.y)});
            }
        }
    }
  return out;
}

double riskSegmentDistance(const RiskPoint& p, const RiskPoint& a, const RiskPoint& b)
{
  const double dx = b.x-a.x, dy = b.y-a.y, len2 = dx*dx + dy*dy;
  const double t = len2 > 0 ? std::clamp(((p.x-a.x)*dx + (p.y-a.y)*dy)/len2, 0.0, 1.0) : 0.0;
  return std::hypot(p.x - a.x - t*dx, p.y - a.y - t*dy);
}

// Distance between a point and a convex polygon (zero if the point is inside)
double riskDistance(const RiskPoint& p, const RiskPolygon& g)
{
  double area = 0.0, distance = std::numeric_limits<double>::infinity();
  bool inside = true;
  for (size_t i = 0; i < g.size(); i++)
    {
      const RiskPoint &a = g[i], &b = g[(i+1)%g.size()];
      area += a.x*b.y - b.x*a.y;
      if (riskCross(a, b, p) < 0) inside = false;
      distance = std::min(distance, riskSegmentDistance(p, a, b));
    }
  // A polygon without area (a contact in a point or along an edge) has no inside
  return (inside && area > 1e-12) ? 0.0 : distance;
}

// Time interval in which a station can be inside a piece of the overlap
std::pair<double, double> riskInterval(const RiskActor& a, const RiskPolygon& g, double horizon)
{
  if (a.speed == 0.0)
    return {0.0, horizon}; // Its stationary footprint contains this intersection.
  double dmin = a.vehicle ? std::numeric_limits<double>::infinity() : riskDistance(a.rear, g), dmax = 0.0;
  for (const auto& p : g)
    {
      const double x = p.x - a.rear.x, y = p.y - a.rear.y;
      const double distance = a.vehicle ? x*a.ux + y*a.uy : std::hypot(x, y);
      if (a.vehicle) dmin = std::min(dmin, distance);
      dmax = std::max(dmax, distance);
    }
  return {std::max(0.0, (dmin-a.length)/a.speed),
          std::min(horizon, dmax/a.speed)};
}

double riskTime(const RiskActor& a, const RiskActor& b, double horizon, double phi)
{
  // Overlap of every piece of the first risk area with every piece of the second one (up to 4 convex pieces)
  std::vector<RiskPolygon> pieces;
  for (const auto& pa : riskRegion(a, horizon, phi)) for (const auto& pb : riskRegion(b, horizon, phi))
    {
      RiskPolygon g = riskClip(pa, pb);
      if (!g.empty()) pieces.push_back(g);
    }
  // The pieces that touch each other form a single overlap area and must be evaluated together: evaluating them one
  // by one would miss the conflicts in which the two stations cross the same area through different pieces
  std::vector<size_t> group(pieces.size());
  for (size_t i = 0; i < pieces.size(); i++) group[i] = i;
  for (size_t pass = 0; pass < pieces.size(); pass++)
    for (size_t i = 0; i < pieces.size(); i++) for (size_t j = i+1; j < pieces.size(); j++)
      if (group[i] != group[j] && !riskClip(pieces[i], pieces[j]).empty())
        group[i] = group[j] = std::min(group[i], group[j]);

  double result = std::numeric_limits<double>::infinity();
  for (size_t g = 0; g < pieces.size(); g++)
    {
      double a_start = std::numeric_limits<double>::infinity(), a_end = 0.0, b_start = a_start, b_end = 0.0;
      bool found = false;
      for (size_t i = 0; i < pieces.size(); i++)
        {
          if (group[i] != g) continue;
          const auto ia = riskInterval(a, pieces[i], horizon), ib = riskInterval(b, pieces[i], horizon);
          a_start = std::min(a_start, ia.first); a_end = std::max(a_end, ia.second);
          b_start = std::min(b_start, ib.first); b_end = std::max(b_end, ib.second);
          found = true;
        }
      const double start = std::max(a_start, b_start), end = std::min(a_end, b_end);
      if (found && start <= end + 1e-9) result = std::min(result, start);
    }
  return result;
}
} // namespace

double tip_risk_time(const tip_actor_t &e, const tip_actor_t &o, double horizon, double phi_deg) {
    // The risk areas start from the rear of each station; coordinates are relative to the ego reference point
    auto actor = [&](const tip_actor_t &a) {
        double ux, uy;
        tip_unit(a, ux, uy);
        const double off = a.vehicle ? a.length : a.length/2;
        return RiskActor{{a.x - e.x - off*ux, a.y - e.y - off*uy}, ux, uy, a.speed, a.length, a.width, a.vehicle};
    };
    return riskTime(actor(e), actor(o), horizon, phi_deg);
}
