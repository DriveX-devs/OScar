#ifndef CAM_VISUALIZER_H
#define CAM_VISUALIZER_H

// Default Node.js server path for the CAM visualizer
#define DEFAULT_CAMVIZ_NODEJS_SERVER_PATH "./js/cam_server.js"

#include <string>
#include "vehicle-visualizer.h"
#include "gpsc.h"

// This class manages the web-based CA Basic Service dashboard (the "CAM visualizer"), which shows in real-time the CAM triggering
// conditions, the kinematic data inserted into the CAMs and the positions in which the CAMs are sent
// It is used like a vehicleVisualizer object and the class is indeed derived from vehicleVisualizer, but it has a different Node.js
// server (see DEFAULT_CAMVIZ_NODEJS_SERVER_PATH) and a different web-based GUI implementation
// The Node.js server is started with startServer() and connectToServer(), while the map is centered with sendMapDraw() and the icon of
// the ego vehicle is moved on the map with sendObjectUpdate(), like in the vehicleVisualizer class
class camVisualizer : public vehicleVisualizer
{
	public:
		// Create a new camVisualizer object with the default IP for the connection to the Node.js server
		camVisualizer(int port);

		// Open the UDP socket for the communication with the Node.js server, like vehicleVisualizer::connectToServer()
		// The socket is then set as non-blocking, because the CAM visualizer is updated by the thread that disseminates
		// the CAMs, and this thread must never wait for the visualizer
		int connectToServer();

		// Send a "CAM" message to tell the server that a new CAM has been sent
		// "cam_data" is the data inserted into the CAM and "timestamp_ms" is the time at which the CAM was generated
		// "motivation" is the reason why the CAM was sent, written as in the log file of the CA Basic Service, or "first"
		// for the first CAM sent after the CA Basic Service has been started
		// "head_diff" (in degrees), "pos_diff" (in meters) and "speed_diff" (in m/s) are the differences with respect to the
		// previous CAM that the CA Basic Service computed to check the CAM triggering conditions
		// The latter can be omitted for the first CAM, since there is no previous CAM
		int sendCAMUpdate(VDPGPSClient::CAM_mandatory_data_t cam_data, int64_t timestamp_ms, std::string motivation,
			double head_diff = 0.0, double pos_diff = 0.0, double speed_diff = 0.0);
};

#endif /* CAM_VISUALIZER_H */

