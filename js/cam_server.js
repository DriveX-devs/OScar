// SPDX-License-Identifier: Apache-2.0
//
// Derived from earlier GPLv2-licensed code by the same copyright holder.
// Relicensed to Apache-2.0 by the copyright holder.

/**
 * This file contains the server logic of the CAM visualizer. The server should always be launched with Node.js
 * (i.e., node cam_server.js). OScar automatically manages the execution of the server and the user normally does not need
 * to launch it manually.
 * The goal of this Node.js server implementation is to receive from OScar (via UDP socket) the position of the ego vehicle
 * and the information about each transmitted CAM (including the triggering condition that caused its transmission), and pass
 * them to the client via socket.io. This Node.js code also sets up an HTTP server for the client (i.e., the browser) to connect to.
 */

const fs = require('fs');
const path = require('path');

// Maximum number of "CAM" messages stored by the server (when it is exceeded, the oldest messages are discarded)
// This is done to keep the web page responsive even when managing a large number of CAMs
const MAX_STORED_CAM_MESSAGES = 50000;

// Read the server port as a command line option
var server_argv = process.argv.slice(2);

if(server_argv.length!=4) {
    console.error("CAMVisualizer: Error. Four arguments are expected and " + server_argv.length.toString() + " were specified.");
    process.exit(1);
} else {
    console.log("CAMVisualizer: HTTP server listening on port: " + server_argv[0]);
    console.log("CAMVisualizer: UDP socket bound at: " + server_argv[1] + ":" +  server_argv[2]);
    console.log("CAMVisualizer: PID of OScar: " + server_argv[3])
}

// Create a new HTTP server with express.static
// The server makes available to the browser the whole folder containing this script, which is the same folder of
// the main vehicle visualizer (see server.js), so that the two web pages can share the same images and libraries
// The only difference is the "index" option: when the browser requests the root address (e.g., with http://localhost:8081),
// it receives the page of the CAM visualizer (cam_index.html) instead of the one of the vehicle visualizer (index.html)
const express = require('express');
const app = express();
app.use(express.static(path.join(__dirname, '/'), {index: 'cam_index.html'}));

const http = require('http').Server(app);

// Create a UDP socket to receive the data from OScar
// 48111 is used as default port
const dgram = require('dgram');
const udpSocket = dgram.createSocket('udp4');

// Bind the socket to the proper address/interface
udpSocket.bind({
    address: server_argv[1],
    port: server_argv[2]
});

// This callback is called when the UDP socket starts "listening" for new packets
udpSocket.on('listening', () => {
    const address = udpSocket.address();
    var bindaddr = address.address;
    var bindport = address.port;
    console.log('CAMVisualizer: UDP connection ready at %s:%s',bindaddr,bindport);

    // Inform OScar that the node.js server execution was successful, by writing to the right FIFO special file
    fs.appendFileSync('/tmp/camvizfifo' + server_argv[3],'STARTED');
});

// map draw message container -> this variable will contain a copy of the "map draw" message received by OScar at the beginning
// It is needed, since, when a new client connects (and it can connect in any moment), the first message which should be sent
// is the "map" message, to let it render the map centered at the right coordinates
var mapmsg = null;

// "CAM" messages container -> this array will contain a copy of the "CAM" messages received by OScar
// It is needed to let a client, which can connect in any moment, show also the CAMs sent before its connection
var cammsgs = [];

// This callback is the most important one, as it is called every time a new UDP packet is received from OScar
// As a new packet is received, its content is forwarded to the client (i.e., the browser) via socket.io
udpSocket.on('message', (msg,rinfo) => {
    // console.log('I have received from %s:%s the message: %s',rinfo.address,rinfo.port,msg);

    // The messages are sent by OScar as C strings, and their terminating null character is removed here
    let msg_str = msg.toString().replace(/\0/g,"");
    let msg_fields = msg_str.split(",");

    // If a "map" initial message is received, and the content appears to be correct, save it inside "mapmsg"
    if(msg_fields[0] === "map") {
        if (msg_fields.length !== 3) {
            console.error("Error: received a corrupted map draw message from OScar.");
            process.exit(1);
        } else if(msg_fields.length === 3 && mapmsg != null) {
            console.error("Error: received twice a map draw message from OScar. This is not allowed");
            process.exit(1);
        } else {
            console.log("CAMVisualizer: Map draw message received from OScar.");
            mapmsg = msg_str;

            // Send the message also to the clients that connected before it was received
            io.sockets.send(mapmsg);
        }
    // If a "terminate" message is received from OScar, just close the server
    } else if(msg_fields[0] === "terminate") {
        // This message is sent to terminate the Node.js server
        console.log("CAMVisualizer: The server received a terminate message. The execution will be terminated.");
        process.exit(0);
    } else {
        // Save a copy of all the "CAM" messages inside "cammsgs"
        // This enables late-connecting clients to receive the information about CAMs sent before their connection
        // Important: for performance and memory usage reasons, only the last MAX_STORED_CAM_MESSAGES messages are stored
        if(msg_fields[0] === "cam") {
            cammsgs.push(msg_str);
            if(cammsgs.length > MAX_STORED_CAM_MESSAGES) {
                cammsgs.shift();
            }
        }

        // Forward the "CAM" messages and all the other messages to the client via socket.io
        io.sockets.send(msg_str);
    }
});

// Initialize socket.io
const io = require('socket.io')(http);

// socket.io connection callback (called every time a client connects)
io.on('connection', (socket) => {
    console.log('CAMVisualizer: A user is connected to the web interface');

    // As soon as a client connects, send the "map" message, in order to make it correctly render the base map,
    // followed by the "CAM" messages received so far
    socket.send(mapmsg);
    cammsgs.forEach((cammsg) => {
        socket.send(cammsg);
    });

    // socket.io message callback (called every time a client sends something to the server - it should
    // never be called in this web application)
    socket.on('message', (msg) => {
    });
});

// Start the HTTP server on the specified port (i.e., on port server_argv[0])
http.listen(server_argv[0], () => {
    console.log("CAMVisualizer: Listening on *:" + server_argv[0]);
});
