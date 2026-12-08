/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/


#pragma once

#include "Module.h"
#include "mbed.h"

#include <stdio.h>
#include <string>
#include <map>
#include <vector>
#include <queue>
using std::string;
	
class StaticQueue {
private:
    struct QueueItem {
        char data[64];
        bool used;
    };
    
    QueueItem* items;
    size_t capacity;
    size_t head;
    size_t tail;
    size_t count;
    
public:
    StaticQueue(void* memory, size_t item_count, size_t item_size) {
        items = static_cast<QueueItem*>(memory);
        capacity = item_count;
        head = tail = count = 0;
        
        for (size_t i = 0; i < capacity; i++) {
            items[i].used = false;
            items[i].data[0] = '\0';
        }
    }
    void clear() {
        head = tail = count = 0;
        for (size_t i = 0; i < capacity; i++) {
            items[i].used = false;
            items[i].data[0] = '\0';  // 可选：清空数据
        }
    }
    
    bool push(const char* str) {
        if (count >= capacity) return false;
        
        strncpy(items[tail].data, str, sizeof(items[tail].data) - 1);
        items[tail].data[sizeof(items[tail].data) - 1] = '\0';
        items[tail].used = true;
        
        tail = (tail + 1) % capacity;
        count++;
        return true;
    }
    
    bool pop(char* output, size_t max_len) {
        if (count == 0) return false;
        
        strncpy(output, items[head].data, max_len - 1);
        output[max_len - 1] = '\0';
        items[head].used = false;
        
        head = (head + 1) % capacity;
        count--;
        return true;
    }
    
    size_t size() const { return count; }
    bool empty() const { return count == 0; }
};

class StreamOutput;

class Player : public Module {
    public:
        Player();

        void on_module_loaded();
        void on_console_line_received( void* argument );
        void on_main_loop( void* argument );
        void on_second_tick(void* argument);
        void on_get_public_data(void* argument);
        void on_set_public_data(void* argument);
        void on_gcode_received(void *argument);
        void on_halt(void *argument);

    private:
        void play_command( string parameters, StreamOutput* stream );
        void progress_command( string parameters, StreamOutput* stream );
        void abort_command( string parameters, StreamOutput* stream );
        void suspend_command( string parameters, StreamOutput* stream );
        void resume_command( string parameters, StreamOutput* stream );
        void goto_command( string parameters, StreamOutput* stream );
        void buffer_command( string parameters, StreamOutput* stream );
        void upload_command( string parameters, StreamOutput* stream );
        void download_command( string parameters, StreamOutput* stream );
        void test_command(string parameters, StreamOutput* stream );
        string extract_options(string& args);

        void set_serial_rx_irq(bool enable);
        int inbyte(StreamOutput *stream, unsigned int timeout_ms);
        int inbytes(StreamOutput *stream, char **buf, int size, unsigned int timeout_ms);
        unsigned int crc16_ccitt(unsigned char *data, unsigned int len);
        int check_crc(int crc, unsigned char *data, unsigned int len);
		
		int decompress(string sfilename, string dfilename, uint32_t sfilesize, StreamOutput* stream);
//		int compressfile(string sfilename, string dfilename, StreamOutput* stream);
        // 2024
        // bool check_cluster(const char *gcode_str, float *x_value, float *y_value, float *distance, float *slope, float *s_value);
        void SendMessage(char cmd, char* s, int size , StreamOutput *stream);

        string filename;

        // soft limit check before a job (soft_limit_check)
        void begin_limit_check();
        bool check_limit_line(const string &raw, unsigned long line);
        bool lc_check_point(const float *p, unsigned long line);
        float lc_to_mcs(int axis, float w) const;
        bool jump_to_line(unsigned long line, StreamOutput *stream);
        struct {
            float wcs[6][3];
            float g92[3], tool[3], mpos[3];
            float min[3], max[3], lim_min[3], lim_max[3];
            int cur_wcs;
            int motion;
            bool metric, absolute, z_known, stop;
        } lc;
        bool soft_limit_check;
        bool checking;
        string last_filename;
        string after_suspend_gcode;
        string before_resume_gcode;

        // goto with state restore: lines before scan_until are only read to collect the machine state
        struct resume_state {
            bool metric;        // G21 / G20
            bool absolute;      // G90 / G91
            int wcs;            // 54..59
            int motion;         // 0 or 1 (last G0/G1, arcs count as 1)
            int tool;           // last T with M6, -1 = none
            int pending_tool;   // T word seen without M6 yet
            int spindle;        // 3, 4 or 5
            float s, f, x, y, z;
            bool has_x, has_y, has_z;
        } rs;
        bool resume_restore_state;
        unsigned long scan_until;
        void scan_resume_line(const string &line);
        void queue_resume_restore();
        void begin_state_scan(unsigned long n);

        // power loss resume (power_loss_resume, power_loss_save_s)
        void resume_job_command(string parameters, StreamOutput *stream);
        void plr_start(const string &name);
        void plr_write_line(unsigned long line);
        void plr_clear();
        bool plr_read(string &name, unsigned long &line);
        unsigned long plr_saved_line;
        unsigned long plr_pending_line;
        int plr_save_s;
        int plr_tick;
        unsigned short plr_name_crc;
        bool plr_enabled;
        bool plr_active;
        bool plr_boot_checked;
        string on_boot_gcode;
        StreamOutput* current_stream;
        StreamOutput* reply_stream;

        char md5_str[64];

        std::queue<string> buffered_queue;
        void clear_buffered_queue();
        void send_play_finish_snapshot_status(); //zqq modify 2026.06.05
        void cleanup_after_play_finish(); //zqq modify 2026.06.09

        FILE* current_file_handler;
        // FILE* temp_file_handler;
        long file_size;
        unsigned long played_cnt;
        unsigned long elapsed_secs;
        unsigned long played_lines;
        unsigned long request_lines;
        unsigned long goto_line;
        unsigned int playing_lines;
        unsigned short int filenameCrc;
        unsigned short int RemoteCrc;
        uint8_t current_motion_mode;
        float saved_position[3]; // only saves XYZ

        // pause on overheating (temperature_control.<name>.pause_temp)
        void overheat_pause_job();
        float overheat_temp;
        float overheat_resume_below;
        float overheat_rpm;
        uint16_t overheat_sensor;
        bool overheat_request;
        bool overheat_paused;
        float slope;
        std::map<uint16_t, float> saved_temperatures;
        unsigned char play_cmd_tpye;
        bool play_done_report; //zqq modify 2026.06.05
        unsigned long play_done_lines; //zqq modify 2026.06.05
        unsigned int play_done_percent; //zqq modify 2026.06.05
        unsigned long play_done_elapsed; //zqq modify 2026.06.05
        uint32_t play_finish_cleanup_until; //zqq modify 2026.06.09
        uint8_t abort_progress_report_count; //zqq modify 2026.08.03
        struct {
            bool on_boot_gcode_enable:1;
            bool booted:1;
            bool home_on_boot:1;
            bool playing_file:1;
            bool leave_heaters_on:1;
            bool override_leave_heaters_on:1;
            bool inner_playing:1;
            bool laser_clustering:1;
        };
};
