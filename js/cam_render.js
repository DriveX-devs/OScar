// SPDX-License-Identifier: Apache-2.0
//
// Derived from earlier GPLv2-licensed code by the same copyright holder.
// Relicensed to Apache-2.0 by the copyright holder.

/**
 * This file contains the client JavaScript logic of the CAM visualizer, in charge of receiving from the server (which in
 * turn receives them from OScar via UDP) the position of the ego vehicle and the information about each transmitted CAM.
 * This script uses the received information in order to render two plots of the CAM triggering conditions, the kinematic
 * data inserted into the last CAM and a Leaflet JS map showing the ego vehicle and the positions in which each CAMs is sent.
 * The server->client communication is realized thanks to socket.io.
 */

// Constant for an unavailable heading value (VIS_HEADING_INVALID)
const VIS_HEADING_INVALID = 361;

// Maximum number of dots (i.e., of CAMs) shown on the map (when it is exceeded, the oldest dots are removed)
// This helps keeping the page responsive when a very large number of CAMs is received, as drawing tens of thousands of dots on the map tmay slow down the page
const MAX_CAM_DOTS = 50000;

// Triggering conditions of the CAMs, with the names and the colors used for them in the plots and on the map
// "motivations" lists the motivations reported by the OScar CA Basic Service that correspond to each triggering condition
const CAM_CONDITIONS = [
	{label: 'Distance', color: '#17becf', motivations: ['position']},
	{label: 'Heading', color: '#bcbd22', motivations: ['heading']},
	// "numPkt" is reported for the last of the consecutive CAMs sent with a reduced T_GenCam, and it is triggered by a timeout too
	{label: 'Timeout', color: '#9467bd', motivations: ['time', 'numPkt']},
	{label: 'Velocity', color: '#d62728', motivations: ['speed']},
	// "joint" may be reported when more than one condition is verified at the same time
	{label: 'Mixed', color: '#2ca02c', motivations: ['joint']},
	// This is not a real triggering condition: it is used for the CAMs sent at a fixed rate with --force-10Hz or --force-20Hz
	// and it is shown in the legends only when at least one of these CAMs is received
	{label: 'Fixed rate', color: '#7f7f7f', motivations: ['10/20Hz_forced'], fixedrate: true}
];

// Names of the conditions listed by a "joint" motivation, in which each condition is identified by a letter (e.g. "joint(HP)")
const JOINT_CONDITIONS = {H: 'Heading', P: 'Distance', S: 'Velocity', T: 'Timeout'};

// Differences (deltas) with respect to the previous CAM that are checked by the triggering conditions, and that are shown when the
// user clicks on the dot of a transmitted CAM on the map.
// For each delta in CAM_DIFFERENCES, "motivation" is the motivation reported when the corresponding condition is the only one that was 
// verified, "letter" identifies the corresponding condition inside a "joint" motivation, "field" is the index of the corresponding field inside the
// "CAM" socket.io message and "format" converts its value into a readable text.
// The time elapsed since the previous CAM is not in this list, since it is computed from the generation times of the CAMs
const CAM_DIFFERENCES = [
	{motivation: 'heading', letter: 'H', field: 12, format: (value) => 'Heading difference: ' + (value > 0 ? '+' : '') + value.toFixed(1) + '°'},
	{motivation: 'position', letter: 'P', field: 13, format: (value) => 'Position difference: ' + value.toFixed(2) + ' m'},
	{motivation: 'speed', letter: 'S', field: 14, format: (value) => 'Speed difference: ' + (value > 0 ? '+' : '') + value.toFixed(2) + ' m/s'}
];

// Bins of the histogram plot of the CAM periodicity, in ms
const PERIODICITY_BINS = [100, 200, 300, 400, 500, 600, 700, 800, 900, 1000];

// Kinematic data shown for the last CAM (top right pane)
// For each piece of data, "field" is the index of its field inside the "CAM" socket.io message, "unavailable" is the value that is
// inserted into the CAM when it is not available, and "format" converts the value inserted into the CAM into a readable text
const CAM_DATA = [
	{label: 'Latitude', field: 3, unavailable: 900000001, format: (value) => (value/1e7).toFixed(7) + '°'},
	{label: 'Longitude', field: 4, unavailable: 1800000001, format: (value) => (value/1e7).toFixed(7) + '°'},
	{label: 'Altitude', field: 5, unavailable: 800001, format: (value) => (value/100).toFixed(2) + ' m'},
	{label: 'Heading', field: 6, unavailable: 3601, format: (value) => (value/10).toFixed(1) + '°'},
	// The speed is inserted into the CAM in ETSI units of [0.01 m/s], but it is shown to the user as km/h
	{label: 'Speed', field: 7, unavailable: 16383, format: (value) => (value/100*3.6).toFixed(1) + ' km/h'},
	{label: 'Longitudinal acceleration', field: 8, unavailable: 161, format: (value) => (value/10).toFixed(1) + ' m/s²'},
	{label: 'Yaw rate', field: 9, unavailable: 32767, format: (value) => (value/100).toFixed(2) + ' °/s'},
	{label: 'Curvature', field: 10, unavailable: 1023, format: (value) => (value/10000).toFixed(4) + ' 1/m'},
	{label: 'Drive direction', field: 11, unavailable: 2, format: (value) => (value === 0 ? 'Forward' : 'Backward')}
];

// Start socket.io()
const socket = io();

// Map reference variable
var leafletmap = null;

// Marker of the ego vehicle, and flag telling if its heading was available the last time the marker was updated
var ego_marker = null;
var ego_heading_available = false;
// Fields of the last "object update" socket.io message received for the ego vehicle, and flag set when the ego vehicle must be drawn
// again, because at least one new message has been received
var last_ego_fields = null;
var ego_render_requested = false;

// Time, as returned by performance.now(), before which the map is not moved again to follow the ego vehicle, and time for
// which the map should be left still after it has been moved, as a multiple of the time that was needed to move it
// Moving the map redraws all the dots of the CAMs, and this takes a long time when tens of thousands of them are visible
var next_follow_time = 0;
const FOLLOW_PAUSE_FACTOR = 4;

// Layer containing the dots drawn on the map (one for each CAM), and array with the same dots, sorted from the oldest to the newest one
var cam_dots_layer = null;
var cam_dots = [];
// Renderer drawing the dots on a canvas, which is much faster than the default renderer when the number of dots is very large
var cam_dots_renderer = null;

// Counter for the number of CAMs received so far
var cam_count = 0;
// Fields of the "CAM" socket.io message of the last CAM, and time (in milliseconds) elapsed between the last CAM and the previous one
var last_cam_fields = null;
var last_cam_periodicity = null;

// Flag set when the plots and the dynamic data must be rendered again, because at least one new CAM has been received
var render_requested = false;

// Elements of the page showing the dynamic data and the legend of the plots, filled in by create_data_tiles() and create_legend()
var data_value_elements = [];
var data_raw_elements = [];
var legend_count_elements = [];
var legend_share_elements = [];

// Parameters for the icons for the ego vehicle (the same used by the vehicle visualizer)
var icon_length_circle = 144;
var icon_height_circle = 143;

var icon_length_car = 225;
var icon_height_car = 300;

var icon_scale_factor = 10;

var egoCarIcon = L.icon({
	iconUrl: './img/ego-car.png',

	iconSize:     [icon_length_car/icon_scale_factor, icon_height_car/icon_scale_factor*1.4], // size of the icon
	iconAnchor:   [icon_length_car/(icon_scale_factor*2), icon_height_car/(icon_scale_factor*2)], // point of the icon which will correspond to marker's location
	popupAnchor:  [0, 0] // point from which the popup should open relative to the iconAnchor
});

// Icon used for the ego vehicle when its heading is not available
var circleIcon = L.icon({
	iconUrl: './img/circle.png',

	iconSize:     [icon_length_circle/icon_scale_factor, icon_height_circle/icon_scale_factor], // size of the icon
	iconAnchor:   [icon_length_circle/(icon_scale_factor*2), icon_height_circle/(icon_scale_factor*2)], // point of the icon which will correspond to marker's location
	popupAnchor:  [0, 0] // point from which the popup should open relative to the iconAnchor
});

// Write the numbers of the plots as in the rest of the page (which is in English), no matter the language set in the browser
Chart.defaults.locale = 'en-US';

// Create the plot showing how many CAMs were sent with each periodicity, divided by triggering condition
// We use here the Chart.js open source (MIT licensed) library
var periodicity_plot = new Chart(document.getElementById('histogramid'), {
	type: 'bar',
	data: {
		labels: PERIODICITY_BINS,
		datasets: CAM_CONDITIONS.map((condition) => ({
			label: condition.label,
			data: new Array(PERIODICITY_BINS.length).fill(0),
			backgroundColor: condition.color,
			// A very thin white border separates the bars of the different triggering conditions, which are stacked on each other
			borderColor: '#ffffff',
			borderWidth: 1
		}))
	},
	options: {
		responsive: true,
		maintainAspectRatio: false,
		animation: false,
		scales: {
			x: {stacked: true, grid: {display: false}, title: {display: true, text: 'CAM inter-transmission time [ms]'}},
			y: {stacked: true, ticks: {precision: 0}, title: {display: true, text: 'Occurrences'}}
		},
		plugins: {
			legend: {display: false},
			// The tooltip shows all the conditions with at least one CAM for the periodicity under the mouse pointer
			tooltip: {mode: 'index', intersect: false, filter: (item) => item.parsed.y > 0}
		}
	}
});

// Create the donut plot showing the share of the CAMs sent due to each triggering condition
var conditions_plot = new Chart(document.getElementById('donutid'), {
	type: 'doughnut',
	data: {
		labels: CAM_CONDITIONS.map((condition) => condition.label),
		datasets: [{
			data: new Array(CAM_CONDITIONS.length).fill(0),
			backgroundColor: CAM_CONDITIONS.map((condition) => condition.color),
			borderColor: '#ffffff',
			borderWidth: 2
		}]
	},
	options: {
		responsive: true,
		maintainAspectRatio: false,
		animation: false,
		cutout: '60%',
		plugins: {
			legend: {display: false}
		}
	}
});

create_legend();
create_data_tiles();

// Receive the messages from the server
socket.on('message', (msg) => {
	if (msg == null) {
		document.getElementById('statusid').textContent = 'Waiting for a connection from OScar';
	} else {
		let msg_fields = msg.split(",");

		switch (msg_fields[0]) {
			// "map draw" message: "map,<lat>,<lon>"
			// This is the first message sent by the server every time the client connects, and it is followed by all the
			// "CAM" socket.io messages received by the server up to that moment
			// The map is drawn centered at the position of the ego vehicle specified in <lat>,<lon>
			// Additionally, ad opposed to the Vehicle Visualizer, to avoid frequent tile requests, the map supports for now only 
			// OpenStreetMap tiles (no mapbox token is passed)
			case 'map':
				if (msg_fields.length !== 3) {
					console.error("CAMVisualizer: Error: received a corrupted map draw message from the server");
				} else {
					console.info("CAMVisualizer: The map will be drawn centered at: ", msg_fields[1], msg_fields[2]);
					document.getElementById('statusid').textContent = '';

					if (leafletmap == null) {
						leafletmap = draw_map(parseFloat(msg_fields[1]), parseFloat(msg_fields[2]));
					}

					// If the client has just connected again, remove the CAMs shown so far, as the server is going to send them again
					clear_cams();
				}
				break;

			// "object update"/ego vehicle update message: "object,<unique object ID>,<lat>,<lon>,<stationtype>,<heading>,<isEgo>"
			// This is the same message sent to the vehicle visualizer, but only the ego vehicle should be sent to the CAM visualizer
			// as an object to be drawn on the map
			case 'object':
				if(msg_fields.length !== 7) {
					console.error("CAMVisualizer: Error: received a corrupted object update message from the server.");
				} else {
					// Draw the ego vehicle only once before the next repaint of the page, like the data of the CAMs: if the page
					// cannot uodate as fast as the messages are received, only the last position is drawn and the page does not lag,
					// letting us maintain a real-time dashboard
					last_ego_fields = msg_fields;
					if(ego_render_requested === false) {
						ego_render_requested = true;
						requestAnimationFrame(render_ego_marker);
					}
				}
				break;

			// "CAM" socket.io message: "cam,<generation time in ms>,<motivation>,<lat>,<lon>,<altitude>,<heading>,<speed>,<longitudinal acceleration>,<yaw rate>,<curvature>,<drive direction>,<heading difference>,<position difference>,<speed difference>"
			// The fields from <lat> to <drive direction> contain the values inserted into the CAM (i.e., in ETSI units)
			// The last three fields contain the differences with respect to the previous CAM that OScar computed to check the
			// triggering conditions, in degrees, meters and m/s
			case 'cam':
				if(msg_fields.length !== 15) {
					console.error("CAMVisualizer: Error: received a corrupted CAM message from the server.");
				} else {
					update_cam(leafletmap,msg_fields);
				}
				break;

			default:
				console.warn("CAMVisualizer: Warning: unknown message type received from the server");
		}
	}
});

// Tell the user when the connection with the server is lost (for instance, because OScar has been terminated)
socket.on('disconnect', () => {
	document.getElementById('statusid').textContent = 'Disconnected from OScar';
});

// This function returns the index, inside CAM_CONDITIONS, of the triggering condition corresponding to a motivation
// reported by OScar, or -1 if no there is no corresponding condition
function get_condition_idx(motivation)
{
	// A "joint" motivation is followed by the list of the verified conditions (e.g. "joint(HP)")
	// We remove the list of conditions, since there is a single "Mixed" triggering condition in the dashboard,
	// corresponding to all kinds of "joint" motivations (then the text better details each of them - see get_condition_text())
	let motivation_name = motivation.split("(")[0];

	return CAM_CONDITIONS.findIndex((condition) => condition.motivations.includes(motivation_name));
}

// This function returns a text describing why a CAM was sent, given the motivation reported by OScar
function get_condition_text(motivation)
{
	let condition_idx = get_condition_idx(motivation);

	// "first" is reported for the first CAM, which is not triggered by any condition
	if(condition_idx < 0) {
		return 'Start of the dissemination';
	}

	let text = CAM_CONDITIONS[condition_idx].label;

	// For a "joint" motivation, add the names of all the conditions that were verified (e.g. "Mixed (Heading + Distance)")
	if(motivation.startsWith("joint(")) {
		let letters = motivation.slice(6,-1).split("");
		text += ' (' + letters.map((letter) => JOINT_CONDITIONS[letter]).join(' + ') + ')';
	}

	return text;
}

// This function returns a text with the deltas with respect to the previous CAM that triggered the current CAM, one for each
// line, given the fields of the "CAM" socket.io message
// The text is empty when the CAM was not triggered by any of the deltas listed in CAM_DIFFERENCES
function get_differences_text(msg_fields)
{
	let motivation = msg_fields[2];
	// A "joint" motivation is followed by the letters of all the conditions that were verified (e.g. "joint(HP)")
	let joint_letters = motivation.startsWith("joint(") ? motivation.slice(6,-1) : "";
	let text = "";

	CAM_DIFFERENCES.forEach((difference) => {
		if(motivation === difference.motivation || joint_letters.includes(difference.letter)) {
			text += "\n" + difference.format(parseFloat(msg_fields[difference.field]));
		}
	});

	return text;
}

// This function is called every time a new CAM is sent, with the fields of the "CAM" socket.io message as argument
// It updates the data shown by the plots and by the top right pane, and it adds a dot on the map corresponding to the current CAM
function update_cam(mapref,msg_fields)
{
	let timestamp = parseInt(msg_fields[1]);
	let motivation = msg_fields[2];
	let condition_idx = get_condition_idx(motivation);

	if(condition_idx < 0 && motivation !== "first") {
		console.warn("CAMVisualizer: Warning: unknown CAM motivation received from the server");
		return;
	}

	// Compute the time elapsed since the previous CAM, which is not available for the first CAM received by the server
	let periodicity = null;
	if(last_cam_fields != null) {
		periodicity = timestamp - parseInt(last_cam_fields[1]);
	}

	cam_count++;
	last_cam_fields = msg_fields;
	last_cam_periodicity = periodicity;

	// The first CAM is not triggered by any condition, so it is not included in the plots
	if(condition_idx >= 0) {
		conditions_plot.data.datasets[0].data[condition_idx]++;

		if(periodicity != null) {
			// The periodicity (CAM inter-transmission time) is rounded to the nearest bin, and possible values outside the plot 
			// (even though they should never occur, unless there is an issue with OScar) are counted in its first or last bin
			let bin_idx = Math.min(Math.max(Math.round(periodicity/100),1),PERIODICITY_BINS.length) - 1;
			periodicity_plot.data.datasets[condition_idx].data[bin_idx]++;
		}
	}

	// Add a dot on the map, in the position inserted into the CAM (if available)
	// If the latitude or longitude are unavailable, the CAM is not drawn on the map, but it is still counted in the plots and in the top right pane
	// The ego vehicle marker is not moved either and remains at the last known position, because OScar skips the ego update when the current position is unavailable
	let cam_lat = parseInt(msg_fields[CAM_DATA[0].field]);
	let cam_lon = parseInt(msg_fields[CAM_DATA[1].field]);

	if(mapref != null && cam_lat !== CAM_DATA[0].unavailable && cam_lon !== CAM_DATA[1].unavailable) {
		let dot;

		if(condition_idx >= 0) {
			// The dots have no outline, as it would hide the colors of the dots when many of them are drawn close to each other
			dot = L.circleMarker([cam_lat/1e7,cam_lon/1e7],{renderer: cam_dots_renderer, radius: 4.5, stroke: false, fillColor: CAM_CONDITIONS[condition_idx].color, fillOpacity: 1});
		} else {
			// The first CAM is shown as a bigger white dot with a black outline
			dot = L.circleMarker([cam_lat/1e7,cam_lon/1e7],{pane: 'firstcampane', radius: 6, color: '#000000', weight: 2, fillColor: '#ffffff', fillOpacity: 1});
		}

		// Text shown by the popup that is opened when the user clicks on each dot: the reason why the CAM was sent, followed
		// by the delta that triggered it and by the time elapsed since the previous CAM
		dot.cam_text = "CAM #" + cam_count + "\n" + get_condition_text(motivation) + get_differences_text(msg_fields);
		if(periodicity != null) {
			dot.cam_text += "\n" + periodicity + " ms after the previous CAM";
		}

		cam_dots_layer.addLayer(dot);
		cam_dots.push(dot);

		if(cam_dots.length > MAX_CAM_DOTS) {
			cam_dots_layer.removeLayer(cam_dots.shift());
		}
	}

	// Render the new data only once before the next repaint of the page, as many CAMs may be received together (this
	// happens when the client connects for the first time and the server sends all the CAMs received so far)
	if(render_requested === false) {
		render_requested = true;
		requestAnimationFrame(render_cam_data);
	}
}

// This function renders the plots, their legend and the dynamic data of the last CAM, after one or more CAMs have been received
function render_cam_data()
{
	render_requested = false;

	periodicity_plot.update();
	conditions_plot.update();

	// Update the legend with the number of CAMs sent due to each triggering condition, and their percentage over all the CAMs sent so far
	let condition_counts = conditions_plot.data.datasets[0].data;
	let condition_total = condition_counts.reduce((sum,count) => sum + count,0);

	for(let i=0;i<CAM_CONDITIONS.length;i++) {
		legend_count_elements[i].textContent = condition_counts[i].toLocaleString('en-US');
		legend_share_elements[i].textContent = condition_total > 0 ? (condition_counts[i]*100/condition_total).toFixed(2) + '%' : '-';

		if(CAM_CONDITIONS[i].fixedrate) {
			document.body.classList.toggle('fixedrate',condition_counts[i] > 0);
		}
	}

	document.getElementById('camcountid').textContent = cam_count.toLocaleString('en-US');

	if(last_cam_fields == null) {
		return;
	}

	// Describe why the last CAM was sent, with a dot colored like the one drawn on the map,
	// and the time elapsed since the previous CAM (if available)
	let last_condition_idx = get_condition_idx(last_cam_fields[2]);
	let last_cam_dot = document.getElementById('lastcamdotid');
	let last_cam_text = get_condition_text(last_cam_fields[2]);

	if(last_cam_periodicity != null) {
		last_cam_text += ", " + last_cam_periodicity + " ms after the previous CAM";
	}

	last_cam_dot.style.display = '';
	last_cam_dot.className = last_condition_idx >= 0 ? 'dot' : 'dot firstcam';
	last_cam_dot.style.background = last_condition_idx >= 0 ? CAM_CONDITIONS[last_condition_idx].color : '';
	document.getElementById('lastcamtextid').textContent = last_cam_text;

	// Show each piece of kinematic data both in a readable form and as it is inserted into the CAM
	for(let i=0;i<CAM_DATA.length;i++) {
		let value = parseInt(last_cam_fields[CAM_DATA[i].field]);

		data_value_elements[i].textContent = value !== CAM_DATA[i].unavailable ? CAM_DATA[i].format(value) : 'Unavailable';
		data_raw_elements[i].textContent = 'In the CAM: ' + value;
	}
}

// This function removes all the CAMs received so far from the plots, from the top right pane and from the map
function clear_cams()
{
	cam_count = 0;
	last_cam_fields = null;
	last_cam_periodicity = null;

	conditions_plot.data.datasets[0].data.fill(0);
	periodicity_plot.data.datasets.forEach((dataset) => {
		dataset.data.fill(0);
	});

	cam_dots_layer.clearLayers();
	cam_dots = [];

	document.getElementById('lastcamdotid').style.display = 'none';
	document.getElementById('lastcamtextid').textContent = '-';
	for(let i=0;i<CAM_DATA.length;i++) {
		data_value_elements[i].textContent = '-';
		data_raw_elements[i].textContent = '';
	}

	render_cam_data();
}

// This function creates the legend shared by the two plots, with one row for each triggering condition
// Each row shows the number of CAMs sent due to the condition and their percentage over all the CAMs, which are updated by render_cam_data()
function create_legend()
{
	let legend = document.getElementById('legendid');
	let header = legend.insertRow();

	['Condition','CAMs','Share'].forEach((title) => {
		let cell = document.createElement('th');
		cell.textContent = title;
		header.appendChild(cell);
	});

	CAM_CONDITIONS.forEach((condition) => {
		let row = legend.insertRow();
		let swatch = document.createElement('span');
		let label_cell = row.insertCell();

		swatch.className = 'swatch';
		swatch.style.background = condition.color;
		label_cell.appendChild(swatch);
		label_cell.appendChild(document.createTextNode(condition.label));

		legend_count_elements.push(row.insertCell());
		legend_share_elements.push(row.insertCell());

		if(condition.fixedrate) {
			row.className = 'fixedrateonly';
		}
	});
}

// This function creates the tiles of the top right pane, one for each piece of the most relevant kinematic data inserted into the last CAM
// Each tile shows a readable value and the value inserted into the CAM, which are updated by render_cam_data()
function create_data_tiles()
{
	CAM_DATA.forEach((data) => {
		let tile = document.createElement('div');
		let label = document.createElement('div');
		let value = document.createElement('div');
		let raw = document.createElement('div');

		tile.className = 'datatile';
		label.className = 'datalabel';
		value.className = 'datavalue';
		raw.className = 'dataraw';

		label.textContent = data.label;
		value.textContent = '-';

		tile.appendChild(label);
		tile.appendChild(value);
		tile.appendChild(raw);
		document.getElementById('datagridid').appendChild(tile);

		data_value_elements.push(value);
		data_raw_elements.push(raw);
	});
}

// This function draws the ego vehicle with the last position and heading received from the server (and, in turn, from OScar)
function render_ego_marker()
{
	ego_render_requested = false;

	update_ego_marker(leafletmap,last_ego_fields[1],parseFloat(last_ego_fields[2]),parseFloat(last_ego_fields[3]),parseFloat(last_ego_fields[5]));
}

// This function is used to update the position (and heading/rotation) of the marker of the ego vehicle on the map
function update_ego_marker(mapref,id,lat,lon,heading)
{
	if(mapref == null) {
		console.error("CAMVisualizer: null map reference when attempting to update the ego vehicle")
	} else {
		let heading_available = heading < VIS_HEADING_INVALID;

		// If the ego vehicle has never been seen before, create a new marker, otherwise just update its position
		if(ego_marker == null) {
			ego_marker = L.marker([lat,lon], {icon: heading_available ? egoCarIcon : circleIcon}).addTo(mapref);
			ego_marker.bindPopup("");
		} else {
			ego_marker.setLatLng([lat,lon]);

			// Set a circular icon when the heading is not available, and the ego vehicle icon when it becomes available again
			if(heading_available !== ego_heading_available) {
				ego_marker.setIcon(heading_available ? egoCarIcon : circleIcon);
			}
		}

		ego_heading_available = heading_available;

		// Update the rotation angle and the popup content (if the heading is unavailable, do not specify any value in degrees)
		if(heading_available) {
			ego_marker.setRotationAngle(heading);
			ego_marker.setPopupContent("ID: "+id+" - Heading: "+heading+" deg");
		} else {
			ego_marker.setRotationAngle(0);
			ego_marker.setPopupContent("ID: "+id+" - Heading: unavailable");
		}

		// If the user did not disable this option, keep the map centered on the ego vehicle
		if(document.getElementById('followid').checked) {
			follow_ego_vehicle(mapref,lat,lon);
		}
	}
}

// This function moves the map to center it on the ego vehicle, unless the ego vehicle is less than one pixel away from the center
// After the map has been moved, it is left still for FOLLOW_PAUSE_FACTOR times the time that was needed to move it.
// This pause is negligible in normal conditions, while it prevents the page from spending most of its time redrawing the dots
// when a very large number of them is visible. In that case only the marker of the ego vehicle moves during the pause.
function follow_ego_vehicle(mapref,lat,lon)
{
	let start_time = performance.now();
	let offset = mapref.latLngToContainerPoint([lat,lon]).subtract(mapref.getSize().divideBy(2));

	if(start_time >= next_follow_time && (Math.abs(offset.x) >= 1 || Math.abs(offset.y) >= 1)) {
		mapref.panTo([lat,lon], {animate: false});

		let end_time = performance.now();
		next_follow_time = end_time + FOLLOW_PAUSE_FACTOR*(end_time - start_time);
	}
}

// This function is used to draw the whole map at the beginning, on which the ego vehicle and the dots of the CAMs will be placed
// It expects as arguments the lat and lon value where the map should be centered
function draw_map(lat,lon) {
	// Create a basic view layer based on OpenStreetMap (occasional use only! Heavy usage is forbidden!)
	// As OpenStreetMap provides tiles up to zoom level 19, they are enlarged when the user zooms in further to better distinguish the dots of the CAMs
	let standardlayer = L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
		maxZoom: 22,
		maxNativeZoom: 19,
		attribution: '&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> contributors | <a href="https://www.openstreetmap.org/fixthemap">Report a problem in the map</a>',
	});

	// Main map object creation (default layer: standardlayer, i.e. OpenStreetMap)
	var mymap = L.map('mapid', {
		center: [lat, lon],
		zoom: 17,
		layers: standardlayer
	});

	// Create the renderer for the dots of the CAMs, and a pane for the dot of the first CAMs, which is placed above all
	// the other dots and below the ego vehicle
	// The tolerance lets the user open the popup of a dot by clicking up to 3 pixels away from it
	cam_dots_renderer = L.canvas({tolerance: 3});
	mymap.createPane('firstcampane').style.zIndex = 450;

	// Create the layer that will contain the dots of the CAMs, with a popup showing the text set by update_cam() for each dot
	cam_dots_layer = L.featureGroup().addTo(mymap);
	cam_dots_layer.bindPopup((dot) => {
		let popup_content = document.createElement('div');
		popup_content.className = 'campopup';
		popup_content.textContent = dot.cam_text;
		return popup_content;
	});

	// Add a checkbox to let the user choose whether the map should be kept centered on the ego vehicle
	let follow_control = L.control({position: 'topright'});
	follow_control.onAdd = () => {
		let container = L.DomUtil.create('label','mapcontrol');
		container.innerHTML = '<input type="checkbox" id="followid" checked> Follow the ego vehicle';
		L.DomEvent.disableClickPropagation(container);
		return container;
	};
	follow_control.addTo(mymap);

	// Stop following the ego vehicle as soon as the user manually moves the map 
	// (this lets the user look at other areas without being forced to follow the ego vehicle)
	mymap.on('dragstart', () => {
		document.getElementById('followid').checked = false;
	});

	// Add a legend with the meaning of the colors of the dots
	let legend_control = L.control({position: 'bottomleft'});
	legend_control.onAdd = () => {
		let container = L.DomUtil.create('div','mapcontrol');
		add_map_legend_row(container,null,'First CAM',false);
		CAM_CONDITIONS.forEach((condition) => {
			add_map_legend_row(container,condition.color,condition.label,condition.fixedrate);
		});
		return container;
	};
	legend_control.addTo(mymap);

	// Print on the console that the map has been successfully rendered
	console.log("CAMVisualizer: Map Created!")

	return mymap;
}

// This function adds a row to the legend of the map, with a dot of a given color followed by a given label
// If no color is specified, the dot is drawn like the one of the first CAM (white with black outline)
function add_map_legend_row(container,color,label,fixedrate)
{
	let row = document.createElement('div');
	let dot = document.createElement('span');

	if(color != null) {
		dot.className = 'dot';
		dot.style.background = color;
	} else {
		dot.className = 'dot firstcam';
	}
	row.appendChild(dot);
	row.appendChild(document.createTextNode(label));

	if(fixedrate) {
		row.className = 'fixedrateonly';
	}

	container.appendChild(row);
}
