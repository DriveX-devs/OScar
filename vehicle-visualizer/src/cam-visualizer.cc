#include <sys/socket.h>
#include <fcntl.h>
#include <iostream>
#include <sstream>
#include "cam-visualizer.h"

camVisualizer::camVisualizer(int port) : vehicleVisualizer(port)
{
	// Set the default HTTP port, Node.js server path and FIFO special file prefix for the CAM visualizer
	// Since the two visualizers can be active at the same time, they shall be all different from the ones of the vehicle visualizer
	m_httpport=8081;
	m_serverpath=DEFAULT_CAMVIZ_NODEJS_SERVER_PATH;
	m_fifoprefix="/tmp/camvizfifo";
}

int
camVisualizer::connectToServer()
{
	if(vehicleVisualizer::connectToServer()<0) {
		return -1;
	}

	// With a non-blocking socket, a message that cannot be sent immediately is discarded, instead of making the caller wait
	if(fcntl(m_sockfd,F_SETFL,fcntl(m_sockfd,F_GETFL,0) | O_NONBLOCK)<0) {
		std::cerr << "Warning: cannot set the UDP socket of the CAM visualizer as non-blocking." << std::endl;
	}

	return 0;
}

int
camVisualizer::sendCAMUpdate(VDPGPSClient::CAM_mandatory_data_t cam_data, int64_t timestamp_ms, std::string motivation,
	double head_diff, double pos_diff, double speed_diff)
{
	if(m_is_connected==false) {
		std::cerr << "Error: attempted to use a non-connected CAM visualizer client." << std::endl;
		exit(EXIT_FAILURE);
	}

	if(m_is_map_sent==false) {
		std::cerr << "Error in CAM visualizer client: attempted to send a CAM update before sending the map draw message." << std::endl;
		exit(EXIT_FAILURE);
	}

	std::ostringstream oss;
	int send_rval=-1;

	// The data is sent exactly as it is inserted into the current CAM (i.e., in ETSI units), and it is converted by the Node.js/JS implementation
	// It is followed by the heading/position/speed differences (deltas) with respect to the previous CAM, which are not part of the CAM and are written
	// with the same precision as in the log file of the CA Basic Service (-L option)
	oss<<"cam,"<<timestamp_ms<<","<<motivation<<","<<cam_data.latitude<<","<<cam_data.longitude<<","<<cam_data.altitude.getValue()<<","
		<<cam_data.heading.getValue()<<","<<cam_data.speed.getValue()<<","<<cam_data.longAcceleration.getValue()<<","
		<<cam_data.yawRate.getValue()<<","<<cam_data.curvature.getValue()<<","<<cam_data.driveDirection<<","
		<<std::to_string(head_diff)<<","<<std::to_string(pos_diff)<<","<<std::to_string(speed_diff);

	std::string msg_string = oss.str();
	char *msg_buffer = new char[msg_string.length()+1];
	std::copy(msg_string.c_str(), msg_string.c_str() + msg_string.length() + 1, msg_buffer);

	send_rval=send(m_sockfd,msg_buffer,msg_string.length()+1,0);

	delete[] msg_buffer;

	return send_rval;
}

