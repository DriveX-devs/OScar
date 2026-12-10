#include "DCC.h"
#include <cassert>
#include <stdexcept>
#include <algorithm>
#include <sstream>


DCC::DCC () = default;

DCC::~DCC() {

    std::cout << "Deleting DCC object..." << std::endl;

    stopDCC();

    if (m_reactive_thread.joinable()) {
        m_reactive_thread.join();
    }
    if (m_adaptive_thread.joinable())
    {
        m_adaptive_thread.join();
    }
    if (m_check_cbr_thread.joinable()) {
        m_check_cbr_thread.join();
    } 
    if (m_check_queue_thread.joinable()) {
        m_check_queue_thread.join();
    } 
    if (m_cbr_g_thread.joinable()) {
        m_cbr_g_thread.join();
    }
}

void DCC::setCBRG(double cbr_g) {
    if (cbr_g < 0.0)
    {
        return;
    }
    m_cbr_g_mutex.lock();
    // Store the last CBR_G computed
    m_CBR_G[1] = m_CBR_G[0];
    // For the first time, set the second CBR_G to 0
    if (m_CBR_G[1] == -1) m_CBR_G[1] = 0.0;
    // Store the new CBR_G
    m_CBR_G[0] = cbr_g;
    m_cbr_g_mutex.unlock();
}

void DCC::setNewCBRL0Hop(double cbr) {
    m_cbr_g_mutex.lock();
    // Store the last and the newest CBR sensed
    m_CBR_L0_Hop[1] = m_CBR_L0_Hop[0];
    m_CBR_L0_Hop[0] = cbr;
    m_cbr_g_mutex.unlock();
}

std::unordered_map<DCC::ReactiveState, DCC::ReactiveParameters> DCC::getConfiguration(double Ton, double currentCBR) {
    std::unordered_map<DCC::ReactiveState, DCC::ReactiveParameters> map;
    // Choose the set of parameters based on Ton
    if(Ton <= 0.5) {
        map = m_reactive_parameters_Ton_500_us;
    } else if (Ton > 0.5 && Ton <= 1) {
        map = m_reactive_parameters_Ton_1ms;
    } else {
        // Default
        map = m_reactive_parameters_Ton_1ms;
    }
    ReactiveState old_state = m_current_state;
    (void) old_state;

    if (currentCBR >= map[m_current_state].cbr_threshold && m_current_state != ReactiveState::Restrictive) {
        // New state up
        m_current_state = static_cast<ReactiveState>(m_current_state + 1);
    } else {
      if (m_current_state != ReactiveState::Relaxed) {
        ReactiveState prev_state = static_cast<ReactiveState> (m_current_state - 1);
        if (currentCBR <= map[prev_state].cbr_threshold) {
            // New state down
            m_current_state = static_cast<ReactiveState>(m_current_state - 1);
        }
      }
    }
    return map;
}

void DCC::setupDCC(unsigned long long dcc_interval, std::string modality, std::string dissemination_interface, float cbr_target, float tolerance, bool verbose, int queue_length, int max_lifetime, std::string log_file, std::string profile_DCC) {
    assert(dcc_interval > 0 && dcc_interval <= MAXIMUM_TIME_WINDOW_DCC);
    assert(modality == "reactive" || modality == "adaptive");
    m_dcc_interval = dcc_interval;
    m_dissemination_interface = dissemination_interface;
    m_verbose = verbose;
    m_tolerance = tolerance;
    m_log_file = log_file;
    m_modality = modality;
    m_CBR_target = cbr_target;
    m_queue_length = queue_length;
    m_lifetime = max_lifetime;
    m_profile = profile_DCC;
    m_main_cbr_reader.setupCBRReader(verbose, dissemination_interface);
    if (m_modality == "adaptive")
    {
        // If adaptive is selected, the additional CBR reader is started
        m_second_cbr_reader.setupCBRReader(verbose, dissemination_interface);
    }
}

bool DCC::waitOrStop(std::chrono::milliseconds delay) {
    std::unique_lock<std::mutex> lock(m_stop_mutex);
    return m_stop_cv.wait_for(lock, delay, [this]{ return m_stop; });
}

void DCC::stopDCC() {
    m_stop_mutex.lock();
    m_stop = true; 
    m_stop_mutex.unlock();
    m_stop_cv.notify_all();

    m_check_queue_mutex.lock();
    m_stop_thread = true; 
    m_check_queue_mutex.unlock();
    m_check_queue_cv.notify_all();
}

void DCC::startDCC() {
  if (m_modality == "adaptive") {
    adaptiveDCC();
  } else {
    reactiveDCC();
  } 
  if (m_queue_length > 0) {
      // If the DCC queue is selected, the thread for queue checking with condition variable is started
        m_check_queue_thread = std::thread(&DCC::checkQueue, this);
  }
  m_cbr_g_thread = std::thread(&DCC::DCCcheckCBRG, this);
}

void DCC::DCCcheckCBRG() {
    pthread_setname_np(pthread_self(), "DCC_checkCBRG_thr");

    bool retry_flag = true;
    if (waitOrStop(std::chrono::milliseconds(m_T_DCC_NET_Trig ))) {
        return;
    }
    do {
        try {
            // Callback for the CBR_G computation from GeoNetworking
            m_cbr_g_callback();
            if (waitOrStop(std::chrono::milliseconds(m_T_DCC_NET_Trig ))) {
                break;
            }
        }
        catch(const std::exception& e) {
            std::cerr << "Error in managing DCC: " << e.what() << std::endl;
            sleep(2);
            retry_flag = false;
        }
    } while(retry_flag);
}

void DCC::functionReactive() {
    pthread_setname_np(pthread_self(), "DCC_functionReactive_thr");

    if (m_dcc_interval == 0 || m_dissemination_interface == "") {
        throw std::runtime_error("DCC not set properly.");
    }

    bool retry_flag = true;
    uint64_t start = get_timestamp_us();
    if (waitOrStop(std::chrono::milliseconds(m_dcc_interval))){
        return;
    }

    do {
        try {
            double currentCbr;
            // Read the new sensed CBR
            std::unique_lock<std::mutex> cbr_lock(m_read_cbr_mutex);
            m_main_cbr_reader.wrapper_start_reading_cbr();
            m_current_cbr = m_main_cbr_reader.get_current_cbr();
            cbr_lock.unlock();
            // Store CBR
            setNewCBRL0Hop(m_current_cbr);
            m_cbr_g_mutex.lock();
            // Choose the profile: ETSI, C2C, CBRG
            if (m_profile == "etsi") {
                // ETSI strategy (default): last sensed CBR
                currentCbr = m_CBR_L0_Hop[0];
            }
            else if (m_profile == "c2c") {
                // Car2Car strategy: average of the last two sensed CBRs
                currentCbr = 0.5 * (m_CBR_L0_Hop[0] + m_CBR_L0_Hop[1]);
            }
            else if (m_profile == "cbrg") {
                // DriveX strategy
                if (m_CBR_G[0] == -1 && m_CBR_G[1] == -1) {
                    // If the CBR_G is not available, adopt the C2C strategy
                    currentCbr = 0.5 * (m_CBR_L0_Hop[0] + m_CBR_L0_Hop[1]);
                }
                // average of the last two calculated CBR_Gs
                else currentCbr = 0.5 * (m_CBR_G[0] + m_CBR_G[1]);
            }
            m_cbr_g_mutex.unlock();

            if (currentCbr != -1.0f) {
                float Ton = getTonpp(); // Milliseconds
                // Collect the state and the parameters associated
                std::unordered_map<ReactiveState, ReactiveParameters> map = getConfiguration(Ton, currentCbr);
                long tx_power = map[m_current_state].tx_power;
                long int_pkt_time = map[m_current_state].tx_inter_packet_time;
                setNewTxPower(map[m_current_state].tx_power, m_dissemination_interface);
                updateTgoAfterStateCheck(map[m_current_state].tx_inter_packet_time);

                if(m_log_file != "") {
                    // Log utility
                    std::ofstream file;
                    file.open(m_log_file, std::ios::app);

                    auto now_unix = static_cast<double>(get_timestamp_us_realtime())/1000000.0;
                    m_gate_mutex.lock();
                    int dropped_lifetime = m_dropped_lifetime;
                    int dropped_full_queue = m_dropped_full_queue;
                    int pkt_to_send = m_pkt_to_send;
                    int pkt_received = m_pkt_received;
                    m_gate_mutex.unlock();

                    float average_aoi_dp0, average_aoi_dp1, average_aoi_dp2, average_aoi_dp3;

                    if (m_packet_sent_dp0 == 0) average_aoi_dp0 = -1;
                    else average_aoi_dp0 = m_cumulative_time_dp0 / m_packet_sent_dp0;
                    m_cumulative_time_dp0 = 0;
                    m_packet_sent_dp0 = 0;

                    if (m_packet_sent_dp1 == 0) average_aoi_dp1 = -1;
                    else average_aoi_dp1 = m_cumulative_time_dp1 / m_packet_sent_dp1;
                    m_cumulative_time_dp1 = 0;
                    m_packet_sent_dp1 = 0;
                    
                    if (m_packet_sent_dp2 == 0) average_aoi_dp2 = -1;
                    else average_aoi_dp2 = m_cumulative_time_dp2 / m_packet_sent_dp2;
                    m_cumulative_time_dp2 = 0;
                    m_packet_sent_dp2 = 0;
                    
                    if (m_packet_sent_dp3 == 0) average_aoi_dp3 = -1;
                    else average_aoi_dp3 = m_cumulative_time_dp3 / m_packet_sent_dp3;
                    m_cumulative_time_dp3 = 0;
                    m_packet_sent_dp3 = 0;

                    file << std::fixed << now_unix << "," << static_cast<long int>(get_timestamp_us()-start) << "," << currentCbr << "," << m_current_state << "," << tx_power << "," << int_pkt_time << "," << dropped_lifetime << "," << dropped_full_queue << "," << pkt_to_send << "," << pkt_received << "," << average_aoi_dp0 << "," << average_aoi_dp1 << "," << average_aoi_dp2 << "," << average_aoi_dp3 << "\n";
                    file.close();
                }
            }
            if (waitOrStop(std::chrono::milliseconds(m_dcc_interval))){
                break;
            }
        }
        catch(const std::exception& e) {
            std::cerr << "Error in managing DCC: " << e.what() << std::endl;
            sleep(2);
            retry_flag = false;
        }
    } while (retry_flag);
}

void DCC::reactiveDCC() {
    m_reactive_thread = std::thread(&DCC::functionReactive, this);
    if (m_verbose) {
        std::cout << "Reactive DCC thread started" << std::endl;
    }
    if (m_log_file != "") {
        std::ofstream file;
        file.open(m_log_file, std::ios::out);
        file << "timestamp_unix_s,timestamp_relative_us,CBR,state,tx_pwr,int_pkt_time,#_dropped_lifetime,#_dropped_full_queue,#_pkt_to_send,#_pkt_received,average_aoi_dp0,average_aoi_dp1,average_aoi_dp2,average_aoi_dp3\n";
        file.close();
    }
}

void DCC::adaptiveDCCCheckCBR() {
    pthread_setname_np(pthread_self(), "DCC_adaptiveDCCCheckCBR_thr");

    bool retry_flag = true;
    if (waitOrStop(std::chrono::milliseconds(m_T_CBR ))) {
        return;
    }

    do {
        try {
            // Read the new sensed CBR
            std::unique_lock<std::mutex> cbr_lock(m_read_cbr_mutex);
            m_second_cbr_reader.wrapper_start_reading_cbr();
            double new_cbr = m_second_cbr_reader.get_current_cbr();
            cbr_lock.unlock();

            if (new_cbr == -1) new_cbr = 0;
            // Store the new CBR
            setNewCBRL0Hop (new_cbr);
            if (waitOrStop(std::chrono::milliseconds(m_T_CBR ))) {
                break;
            }
        }
        catch(const std::exception& e) {
            std::cerr << "Error in managing DCC: " << e.what() << std::endl;
            sleep(2);
            retry_flag = false;
        }
    }
    while(retry_flag);
}


void DCC::functionAdaptive() {
    pthread_setname_np(pthread_self(), "DCC_functionAdaptive_thr");

    if (m_dcc_interval == 0 || m_dissemination_interface == "") {
        throw std::runtime_error("DCC not set properly.");
    }
    
    bool retry_flag = true;
    uint64_t start = get_timestamp_us();
    if (waitOrStop(std::chrono::milliseconds(m_dcc_interval))) {
        return;
    }
    do {
        try {
            std::unique_lock<std::mutex> cbr_lock(m_read_cbr_mutex);
            // Read and store the new sensed CBR
            m_main_cbr_reader.wrapper_start_reading_cbr();
            double currentCbr = m_main_cbr_reader.get_current_cbr();
            setNewCBRL0Hop (currentCbr);
            cbr_lock.unlock();
            if (currentCbr != -1.0f) {
                // Step 1: update CBR_ITS with the moving average
                m_cbr_g_mutex.lock();
                if (m_CBR_its != -1) {
                    if (m_CBR_G[0] == -1 && m_CBR_G[1] == -1) {
                        m_CBR_its = 0.5 * m_CBR_its + 0.5 * ((m_CBR_L0_Hop[0] + m_CBR_L0_Hop[1]) / 2);
                    } else {
                        m_CBR_its = 0.5 * m_CBR_its + 0.5 * ((m_CBR_G[0] + m_CBR_G[1]) / 2);
                    }
                } else {
                    if (m_CBR_G[0] == -1 && m_CBR_G[1] == -1) {
                        m_CBR_its = (m_CBR_L0_Hop[0] + m_CBR_L0_Hop[1]) / 2;
                    } else {
                        m_CBR_its = (m_CBR_G[0] + m_CBR_G[1]) / 2;
                    }
                }
                m_cbr_g_mutex.unlock();

                // Step 2: calculate the new delta offset
                float delta_offset;
                if ((m_CBR_target - m_CBR_its) > 0) {
                    delta_offset = std::min (m_beta * (m_CBR_target - m_CBR_its), m_Gmax);
                } else {
                    delta_offset = std::max (m_beta * (m_CBR_target - m_CBR_its), m_Gmin);
                }

                // Step 3: calculate the new value for delta
                float old_delta = getDelta();
				if (old_delta == 0) {
					old_delta = m_Ton_pp / 100.0 > 1e-3 ? m_Ton_pp / 100.0 : 1e-3;
				}
                float new_delta = (1 - m_alpha) * old_delta + delta_offset;

                // Step 4: clip delta value
                if (new_delta > m_delta_max) {
                    new_delta = m_delta_max;
                }

                // Step 5: clip delta value
                if (new_delta < m_delta_min) {
                    new_delta = m_delta_min;
                }

                // Call functions to update delta to the new value and to update Tgo/Toff
                updateDelta(new_delta);
                updateTgoAfterDeltaUpdate();

                if(m_log_file != "")
                {
                    std::ofstream file;
                    file.open(m_log_file, std::ios::app);

                    auto now_unix = static_cast<double>(get_timestamp_us_realtime())/1000000.0;

                    m_gate_mutex.lock();
                    int dropped_full_queue = m_dropped_full_queue;
                    int dropped_lifetime = m_dropped_lifetime;
                    int pkt_to_send = m_pkt_to_send;
                    int pkt_received = m_pkt_received;
                    m_gate_mutex.unlock();
                    
                    float average_aoi_dp0, average_aoi_dp1, average_aoi_dp2, average_aoi_dp3;

                    if (m_packet_sent_dp0 == 0) average_aoi_dp0 = -1;
                    else average_aoi_dp0 = m_cumulative_time_dp0 / m_packet_sent_dp0;
                    m_cumulative_time_dp0 = 0;
                    m_packet_sent_dp0 = 0;

                    if (m_packet_sent_dp1 == 0) average_aoi_dp1 = -1;
                    else average_aoi_dp1 = m_cumulative_time_dp1 / m_packet_sent_dp1;
                    m_cumulative_time_dp1 = 0;
                    m_packet_sent_dp1 = 0;
                    
                    if (m_packet_sent_dp2 == 0) average_aoi_dp2 = -1;
                    else average_aoi_dp2 = m_cumulative_time_dp2 / m_packet_sent_dp2;
                    m_cumulative_time_dp2 = 0;
                    m_packet_sent_dp2 = 0;
                    
                    if (m_packet_sent_dp3 == 0) average_aoi_dp3 = -1;
                    else average_aoi_dp3 = m_cumulative_time_dp3 / m_packet_sent_dp3;
                    m_cumulative_time_dp3 = 0;
                    m_packet_sent_dp3 = 0;

                    file << std::fixed << now_unix << "," << static_cast<long int>(get_timestamp_us()-start) << "," << currentCbr << "," << m_CBR_its << "," << new_delta << "," << m_Toff_ms <<"," << dropped_lifetime << "," << dropped_full_queue << "," << pkt_to_send << "," << pkt_received << "," << average_aoi_dp0 << "," << average_aoi_dp1 << "," << average_aoi_dp2 << "," << average_aoi_dp3 << "\n";
                    file.close();
                }
            }
            if (waitOrStop(std::chrono::milliseconds(m_dcc_interval))) {
                break;
            }
        }
        catch(const std::exception& e)
        {
            std::cerr << "Error in managing DCC: " << e.what() << std::endl;
            sleep(2);
            retry_flag = false;
        }
    } while (retry_flag);
}

void DCC::adaptiveDCC()
{
    m_check_cbr_thread = std::thread(&DCC::adaptiveDCCCheckCBR, this);
    m_adaptive_thread = std::thread(&DCC::functionAdaptive, this);

    if (m_verbose)
    {
        std::cout << "Adaptive DCC thread started" << std::endl;
    }
    if (m_log_file != "")
    {
        std::ofstream file;
        file.open(m_log_file, std::ios::out);
        file << "timestamp_unix_s,timestamp_relative_us,currentCBR,CBRITS,new_delta,int_pkt_time,#_dropped_lifetime,#_dropped_full_queue,#_pkt_to_send,#_pkt_received,average_aoi_dp0,average_aoi_dp1,average_aoi_dp2,average_aoi_dp3\n";
        file.close();
        // Remove .txt from log_file for Toff log name
        std::string file_log = "Log_Toff.csv";
        std::ofstream file_toff;
        file_toff.open(file_log, std::ios::out);
        file_toff << "timestamp_unix_s,Toff_ms,place\n";
        file_toff.close();
    }
}

void DCC::updateTgoAfterTransmission()
{
    struct timespec tv;
    clock_gettime (CLOCK_MONOTONIC, &tv);
    double now = static_cast<double>((tv.tv_sec * 1e9 + tv.tv_nsec)/1e6);
    double aux;
    m_gate_mutex.lock();
    if (m_Ton_pp / m_delta > 25)
    {
        aux = m_Ton_pp / m_delta;
    }
    else
    {
        aux = 25;
    }
    m_gate_mutex.unlock();

    if (aux > 1000)
    {
        aux = 1000;
    }
    m_gate_mutex.lock();
    // Store time when the transmission happens
    m_Tpg_ms = now;
    // Compute next time gate will be open
    m_Tgo_ms = m_Tpg_ms + aux;
    // Store the Toff
    m_Toff_ms = aux;
    if (m_log_file != "")
    {
        std::string file_log = "Log_Toff.csv";
        std::ofstream file_toff;
        file_toff.open(file_log, std::ios::app);

        auto now_unix = static_cast<double>(get_timestamp_us_realtime())/1000000.0;

        file_toff << std::fixed << now_unix << "," << m_Toff_ms << "," << "0" << "\n";
        file_toff.close();
    }
    m_gate_mutex.unlock();
    // If the queue mechanism is active, wake up the condition variable for DCC queue
    if (m_queue_length > 0) m_check_queue_cv.notify_all();
}

void DCC::updateTgoAfterDeltaUpdate()
{
    struct timespec tv;
    clock_gettime (CLOCK_MONOTONIC, &tv);
    double now = static_cast<double>((tv.tv_sec * 1e9 + tv.tv_nsec)/1e6);
    if (checkGateOpen(now))
    {
        // Update just if the gate is currently closed, otherwise return
        return;
    }
    m_gate_mutex.lock();
    double aux = m_Ton_pp / m_delta;
    double frac = (m_Tgo_ms - now) / (m_Tgo_ms - m_Tpg_ms);
    double update = aux * frac + (now - m_Tpg_ms);
    // Clamp update between 25 and 1000
    if (update < 25) update = 25;
    if (update > 1000) update = 1000;
    // Update next time the gate will be open
    m_Tgo_ms = m_Tpg_ms + update;
    // Store Toff
    m_Toff_ms = update;
    if (m_log_file != "")
    {
        std::string file_log = "Log_Toff.csv";
        std::ofstream file_toff;
        file_toff.open(file_log, std::ios::app);

        auto now_unix = static_cast<double>(get_timestamp_us_realtime())/1000000.0;

        file_toff << std::fixed << now_unix << "," << m_Toff_ms << "," << "1" << "\n";
        file_toff.close();
    }
    m_gate_mutex.unlock();
    // If the queue mechanism is active, wake up the condition variable for DCC queue
    if (m_queue_length > 0) m_check_queue_cv.notify_all();
}

bool DCC::checkGateOpen(double now)
{
    m_gate_mutex.lock();
    // Return true if the gate is open now
    bool ret = (now - m_last_tx) >= m_Toff_ms;
    m_gate_mutex.unlock();
    return ret;
}

void DCC::updateTonpp(ssize_t pktSize)
{
    double bits = pktSize * 8;
    double tx_duration_s = static_cast<double>(bits) / m_bitrate_bps;
    double total_duration_s = tx_duration_s + (68e-6); // 68 µs extra
    m_gate_mutex.lock();
    m_Ton_pp = total_duration_s * 1000.0;
    m_gate_mutex.unlock();
}

float DCC::getTonpp()
{
    m_gate_mutex.lock();
    float ret = m_Ton_pp;
    m_gate_mutex.unlock();
    return ret;
}

void DCC::updateTgoAfterStateCheck(uint32_t Toff)
{
    struct timespec tv;
    clock_gettime (CLOCK_MONOTONIC, &tv);
    double now = static_cast<double>((tv.tv_sec * 1e9 + tv.tv_nsec)/1e6);
    m_gate_mutex.lock();
    // Update next time the gate will be open
    m_Tgo_ms = now + Toff;
    // Store Toff
    m_Toff_ms = Toff;
    if (m_log_file != "")
    {
        std::string file_log = "Log_Toff.csv";
        std::ofstream file_toff;
        file_toff.open(file_log, std::ios::app);

        auto now_unix = static_cast<double>(get_timestamp_us_realtime())/1000000.0;

        file_toff << std::fixed << now_unix << "," << m_Toff_ms << "," << "3" << "\n";
        file_toff.close();
    }
    m_gate_mutex.unlock();
    // If the queue mechanism is active, wake up the condition variable for DCC queue
    if (m_queue_length > 0) m_check_queue_cv.notify_all();
}

void DCC::cleanQueues(double now) {
    // Utility to clean the DCC queues, following the packet lifetime constraint
    for(auto it = m_dcc_queue_dp0.begin(); it != m_dcc_queue_dp0.end();) {
        if (now > it->time + m_lifetime) {
            m_dropped_lifetime++;
            it = m_dcc_queue_dp0.erase(it);
        } else {
            ++it;
        }
    }

    for(auto it = m_dcc_queue_dp1.begin(); it != m_dcc_queue_dp1.end();)
    {
        if (now > it->time + m_lifetime)
        {
            m_dropped_lifetime++;
            it = m_dcc_queue_dp1.erase(it);
        }
        else
        {
            ++it;
        }
    }
    
    for(auto it = m_dcc_queue_dp2.begin(); it != m_dcc_queue_dp2.end();)
    {
        if (now > it->time + m_lifetime)
        {
            m_dropped_lifetime++;
            it = m_dcc_queue_dp2.erase(it);
        }
        else
        {
            ++it;
        }
    }
    
    for(auto it = m_dcc_queue_dp3.begin(); it != m_dcc_queue_dp3.end();)
    {
        if (now > it->time + m_lifetime)
        {
            m_dropped_lifetime++;
            it = m_dcc_queue_dp3.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

void 
DCC::enqueue(int priority, Packet p)
{
    if (m_queue_length == 0)
    {
        // There is no queue, the pkt is directly discarded
        m_gate_mutex.lock();
        m_dropped_full_queue ++;
        m_gate_mutex.unlock();
        return;
    }
    bool inserted = false;
    struct timespec tv;
    clock_gettime (CLOCK_MONOTONIC, &tv);
    double now = static_cast<double>((tv.tv_sec * 1e9 + tv.tv_nsec)/1e6);
    m_gate_mutex.lock();
    // Clean the queues before insertion
    cleanQueues(now);
    switch(priority)
    {
        case 0:
        if (m_dcc_queue_dp0.size() < m_queue_length)
        {
            // The queue is not full, we can accept a new packet
            p.priority = 0;
            m_dcc_queue_dp0.push_back(p);
            inserted = true;
        }
        break;
        case 1:
        if (m_dcc_queue_dp1.size()< m_queue_length)
        {
            // The queue is not full, we can accept a new packet
            p.priority = 1;
            m_dcc_queue_dp1.push_back(p);
            inserted = true;
        }
        break;
        case 2:
        if (m_dcc_queue_dp2.size() < m_queue_length)
        {
            // The queue is not full, we can accept a new packet
            p.priority = 2;
            m_dcc_queue_dp2.push_back(p);
            inserted = true;
        }
        break;
        case 3:
        if (m_dcc_queue_dp3.size() < m_queue_length)
        {
            // The queue is not full, we can accept a new packet
            p.priority = 3;
            m_dcc_queue_dp3.push_back(p);
            inserted = true;
        }
        break;
    }
    m_gate_mutex.unlock();
    if (inserted) {
        // If an insertion has been done and the queue mechanism is active, wake up the condition variable for DCC queue
        m_check_queue_cv.notify_all();
    } else {
		m_gate_mutex.lock();
		m_dropped_full_queue ++;
		m_gate_mutex.unlock();
	}
}

std::tuple<bool, Packet>
DCC::dequeue(int priority)
{
    struct timespec tv;
    clock_gettime (CLOCK_MONOTONIC, &tv);
    double now = static_cast<double>((tv.tv_sec * 1e9 + tv.tv_nsec)/1e6);
    m_gate_mutex.lock();
    // Clean queues before extract packets
    cleanQueues(now);
    Packet pkt;
    bool found = false;

    // Extract packets following the priority system between queues, and the FIFO approach on the single queue
    if (m_dcc_queue_dp0.size() > 0 && priority >= 0)
    {
        pkt = *m_dcc_queue_dp0.begin();
        m_dcc_queue_dp0.erase(m_dcc_queue_dp0.begin());
        found = true;
    } else if (m_dcc_queue_dp1.size() > 0 && priority >= 1)
    {
        pkt = *m_dcc_queue_dp1.begin();
        m_dcc_queue_dp1.erase(m_dcc_queue_dp1.begin());
        found = true;
    } else if (m_dcc_queue_dp2.size() > 0 && priority >= 2)
    {
        pkt = *m_dcc_queue_dp2.begin();
        m_dcc_queue_dp2.erase(m_dcc_queue_dp2.begin());
        found = true;
    } else if (m_dcc_queue_dp3.size() > 0 && priority >= 3)
    {
        pkt = *m_dcc_queue_dp3.begin();
        m_dcc_queue_dp3.erase(m_dcc_queue_dp3.begin());
        found = true;
    }
    
    m_gate_mutex.unlock();
    return {found, pkt};
}

void DCC::checkQueue() {
    // Condition variable to send packets from queues, if possible
    pthread_setname_np(pthread_self(), "DCC_checkQueue_thr");

    std::unique_lock<std::mutex> lock(m_check_queue_mutex);

    while (!m_stop_thread) {
        struct timespec tv;
        clock_gettime (CLOCK_MONOTONIC, &tv);
        double now = static_cast<double>((tv.tv_sec * 1e9 + tv.tv_nsec)/1e6);

        m_gate_mutex.lock();

        // Calculate the time elapsed from the last transmission
        double elapsed = now - m_last_tx;
        // Calculate the new waiting time for the next transmission
        double wait_time = (m_Toff_ms >= elapsed) ? (m_Toff_ms - elapsed) : 0.0;
        // Check whether the queues are empty
        bool queues_have_packets = !(m_dcc_queue_dp0.empty() && m_dcc_queue_dp1.empty() && m_dcc_queue_dp2.empty() && m_dcc_queue_dp3.empty());
        
        if (elapsed >= m_Toff_ms && queues_have_packets) {
            // Clock is off, perform actions
            lock.unlock();

            // Gate is opened
            // Set priority = 4 (maximum is 3) so that the dequeue will check all the priority queues
            m_gate_mutex.unlock();
            std::tuple<bool, Packet> value = this->dequeue(4);
            bool status = std::get<0>(value);
			if (status) {
                // There is a candidate
                Packet pkt_to_send = std::get<1>(value);
                // Callback to the GeoNetworking
                m_send_callback(pkt_to_send);
            }
            lock.lock();
        } else {
            // Condition variable mechanism
            // Wait until: Toff expires, Toff changes, queue changes
            m_gate_mutex.unlock();
            m_check_queue_cv.wait_for(lock, std::chrono::milliseconds(static_cast<int64_t>(wait_time)), [&]{
                std::lock_guard<std::mutex> gate_lock(m_gate_mutex);
                clock_gettime(CLOCK_MONOTONIC, &tv);
                now = static_cast<double>((tv.tv_sec * 1e9 + tv.tv_nsec)/1e6);
                elapsed = now - m_last_tx;
                bool are_queues_empty = m_dcc_queue_dp0.empty() && m_dcc_queue_dp1.empty() && m_dcc_queue_dp2.empty() && m_dcc_queue_dp3.empty();
                return (elapsed >= m_Toff_ms && !are_queues_empty) || m_stop_thread;
            });
        }
    }
}

void DCC::setSendCallback(std::function<void(const Packet&)> cb) {
    // Sending callback for the GeoNetworking
    m_send_callback = std::move(cb);
}

void DCC::setCBRGCallback (std::function<void()> cb)
{
    // CBR_G callback for the GeoNetworking
    m_cbr_g_callback = std::move(cb);
}

void DCC::updateAoI (int priority, double time)
{
    // Age of Information utility for logs
    switch(priority)
    {
        case 0:
        m_packet_sent_dp0 ++;
        m_cumulative_time_dp0 = m_cumulative_time_dp0 + time;
        break;
        case 1:
        m_packet_sent_dp1 ++;
        m_cumulative_time_dp1 = m_cumulative_time_dp1 + time;
        break;
        case 2:
        m_packet_sent_dp2 ++;
        m_cumulative_time_dp2 = m_cumulative_time_dp2 + time;
        break;
        case 3:
        m_packet_sent_dp3 ++;
        m_cumulative_time_dp3 = m_cumulative_time_dp3 + time;
        break;
    }
}
