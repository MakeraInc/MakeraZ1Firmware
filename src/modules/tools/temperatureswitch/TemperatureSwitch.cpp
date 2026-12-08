/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

/*
TemperatureSwitch is an optional module that will automatically turn on or off a switch
based on a setpoint temperature. It is commonly used to turn on/off a cooling fan or water pump
to cool the hot end's cold zone. Specifically, it turns one of the small MOSFETs on or off.

Author: Michael Hackney, mhackney@eclecticangler.com
*/

#include "TemperatureSwitch.h"
#include "libs/Module.h"
#include "libs/Kernel.h"
#include "modules/tools/temperaturecontrol/TemperatureControlPublicAccess.h"
#include "SwitchPublicAccess.h"
#include "LaserPublicAccess.h"

#include "utils.h"
#include "Gcode.h"
#include "Config.h"
#include "ConfigValue.h"
#include "checksumm.h"
#include "PublicData.h"
#include "StreamOutputPool.h"
#include "TemperatureControlPool.h"
#include "mri.h"

#define temperatureswitch_checksum                      CHECKSUM("temperatureswitch")
#define enable_checksum                                 CHECKSUM("enable")
#define temperatureswitch_threshold_temp_checksum 	    CHECKSUM("threshold_temp")
#define temperatureswitch_cooldown_power_init_checksum  CHECKSUM("cooldown_power_init")
#define temperatureswitch_cooldown_power_step_checksum  CHECKSUM("cooldown_power_step")
#define temperatureswitch_cooldown_power_laser_checksum CHECKSUM("cooldown_power_laser")
#define temperatureswitch_cooldown_delay_checksum       CHECKSUM("cooldown_delay")
#define temperatureswitch_curve_checksum                CHECKSUM("curve")
#define temperatureswitch_curve_start_temp_checksum     CHECKSUM("curve_start_temp")
#define temperatureswitch_curve_step_temp_checksum      CHECKSUM("curve_step_temp")

#define temperatureswitch_switch_checksum               CHECKSUM("switch")
#define designator_checksum                             CHECKSUM("designator")
#define playspindlefanvalue_checksum					CHECKSUM("playspindlefanvalue")
#define spindlefan_checksum								CHECKSUM("spindlefan")

TemperatureSwitch::TemperatureSwitch()
{
}

TemperatureSwitch::~TemperatureSwitch()
{
    THEKERNEL->unregister_for_event(ON_SECOND_TICK, this);
    THEKERNEL->unregister_for_event(ON_GCODE_RECEIVED, this);
}

// Load module
void TemperatureSwitch::on_module_loaded()
{
    vector<uint16_t> modulist;
    // allow for multiple temperature switches
    THEKERNEL->config->get_module_list(&modulist, temperatureswitch_checksum);
    for (auto m : modulist) {
        load_config(m);
    }

    // no longer need this instance as it is just used to load the other instances
    delete this;
}

TemperatureSwitch* TemperatureSwitch::load_config(uint16_t modcs)
{
    // see if enabled
    if (!THEKERNEL->config->value(temperatureswitch_checksum, modcs, enable_checksum)->by_default(false)->as_bool()) {
        return nullptr;
    }

    // load settings from config file
    string switchname = THEKERNEL->config->value(temperatureswitch_checksum, modcs, temperatureswitch_switch_checksum)->by_default("")->as_string();
    if(switchname.empty()) {
		// no switch specified so invalid entry
		THEKERNEL->streams->printf("WARNING TEMPERATURESWITCH: no switch specified\n");
		return nullptr;
    }

    // create a new temperature switch module
    TemperatureSwitch *ts= new TemperatureSwitch();

    ts->temperatureswitch_switch_cs= get_checksum(switchname); // checksum of the switch to use

    ts->temperatureswitch_threshold_temp = THEKERNEL->config->value(temperatureswitch_checksum, modcs, temperatureswitch_threshold_temp_checksum)->by_default(35.0f)->as_number();
    ts->temperatureswitch_cooldown_power_init = THEKERNEL->config->value(temperatureswitch_checksum, modcs, temperatureswitch_cooldown_power_init_checksum)->by_default(50.0f)->as_number();
    ts->temperatureswitch_cooldown_power_step = THEKERNEL->config->value(temperatureswitch_checksum, modcs, temperatureswitch_cooldown_power_step_checksum)->by_default(10.0f)->as_number();
    ts->temperatureswitch_cooldown_power_laser = THEKERNEL->config->value(temperatureswitch_checksum, modcs, temperatureswitch_cooldown_power_laser_checksum)->by_default(80.0f)->as_number();
    ts->temperatureswitch_cooldown_delay = THEKERNEL->config->value(temperatureswitch_checksum, modcs, temperatureswitch_cooldown_delay_checksum)->by_default(180)->as_number();
    // optional fan curve, e.g. "curve 20,35,50,75,100" = power at 20C, 30C, 40C, 50C, 60C ("off" = not used)
    string curve = THEKERNEL->config->value(temperatureswitch_checksum, modcs, temperatureswitch_curve_checksum)->by_default("")->as_string();
    // anything not starting with a number (e.g. "off") means no curve
    if (!curve.empty() && ((curve[0] >= '0' && curve[0] <= '9') || curve[0] == '.')) {
        ts->temperatureswitch_curve = parse_number_list(curve.c_str());
    }
    ts->temperatureswitch_curve_start_temp = THEKERNEL->config->value(temperatureswitch_checksum, modcs, temperatureswitch_curve_start_temp_checksum)->by_default(20.0f)->as_number();
    ts->temperatureswitch_curve_step_temp = THEKERNEL->config->value(temperatureswitch_checksum, modcs, temperatureswitch_curve_step_temp_checksum)->by_default(10.0f)->as_number();
    if (ts->temperatureswitch_curve_step_temp <= 0) {
        ts->temperatureswitch_curve_step_temp = 10.0f;
    }

    ts->playspindlefanvalue = THEKERNEL->config->value( playspindlefanvalue_checksum )->by_default(30)->as_number();
    THEKERNEL->set_PlaySpindleFanValue(ts->playspindlefanvalue);

    // set initial state
    ts->cooldown_delay_counter = -1;

    ts->register_for_event(ON_SECOND_TICK);
    
    ts->module_checksum = modcs;

    return ts;
}

void TemperatureSwitch::on_gcode_received(void *argument)
{
}

// Called once a second but we only need to service on the cooldown and heatup poll intervals
void TemperatureSwitch::on_second_tick(void *argument)
{
	bool ok;
	if (THEKERNEL->get_laser_mode()) {
		
	    if(CARVERA == THEKERNEL->factory_set->MachineModel)
	    {
	    	if (cooldown_delay_counter != -88)
	    		THEKERNEL->streams->printf("Laser on, Turn on spindle fan...\r\n");
	    	struct pad_switch pad;
	    	pad.state = true;
	    	pad.value = temperatureswitch_cooldown_power_laser;
		    ok = PublicData::set_value(switch_checksum, this->temperatureswitch_switch_cs, state_value_checksum, &pad);
		    if (!ok) {
		        THEKERNEL->streams->printf("Error turn on spindle fan.\r\n");
		    }
		    cooldown_delay_counter = -88;
		}
	} else {
		float current_temp = 0;
		
		if(CARVERA == THEKERNEL->factory_set->MachineModel)
	    {
	    	current_temp = this->get_highest_temperature();
	    }
	    if( (CARVERA_AIR == THEKERNEL->factory_set->MachineModel) || ( MAKERA_Z1 == THEKERNEL->factory_set->MachineModel ) || (MAKERA_Z1Pro == THEKERNEL->factory_set->MachineModel))
	    {
	    	current_temp = this->get_temperature();
	    }
	    
	    if( (this->temperatureswitch_switch_cs == spindlefan_checksum) && ((MAKERA_Z1 == THEKERNEL->factory_set->MachineModel)||(MAKERA_Z1Pro == THEKERNEL->factory_set->MachineModel)) && (THEKERNEL->is_AutoClean() || THEKERNEL->is_PlaySpindleFan()))
	    {
	    	if (THEKERNEL->is_AutoClean())
	    	{
	    		struct pad_switch pad;
			    pad.state = true;
			    pad.value = 100;
			    ok = PublicData::set_value(switch_checksum, this->temperatureswitch_switch_cs, state_value_checksum, &pad);
			    if (!ok) {
				    THEKERNEL->streams->printf("Error turn on fan.\r\n");		        
			    }
			    cooldown_delay_counter = -77;
	    	}
	    	else if(THEKERNEL->is_PlaySpindleFan()){
		    	float padvalue = 0;
		    	if (current_temp >= this->get_on_temperature()) {
			    	padvalue = this->get_cooldown_power(current_temp);
					struct pad_switch pad;
				    bool ok = false;
				    ok = PublicData::get_value(switch_checksum, this->temperatureswitch_switch_cs, 0, &pad);
				    if (ok) {
				    	padvalue = (pad.manualvalue > padvalue) ? pad.manualvalue : padvalue; //zqq modify 2026.07.21
				    	if(padvalue != pad.value){ //zqq modify 2026.07.21
				    		pad.state = true;
			    			pad.value = padvalue;
			    			PublicData::set_value(switch_checksum, this->temperatureswitch_switch_cs, state_value_checksum, &pad);
			    				
			    			cooldown_delay_counter = -77;
				    	}
				    }
				}
				
			}
	    }
	    else
	    {
		    if (current_temp >= this->get_on_temperature()) {
		    	struct pad_switch pad;
		    	ok = PublicData::get_value(switch_checksum, this->temperatureswitch_switch_cs, 0, &pad); //zqq modify 2026.07.21
		    	if (ok) { //zqq modify 2026.07.21
		    		pad.state = true;
		    		float tempvalue = this->get_cooldown_power(current_temp); //zqq modify 2026.07.21
		    		pad.value = (pad.manualvalue > tempvalue) ? pad.manualvalue : tempvalue; //zqq modify 2026.07.21
			    	ok = PublicData::set_value(switch_checksum, this->temperatureswitch_switch_cs, state_value_checksum, &pad); //zqq modify 2026.07.21
		    	} //zqq modify 2026.07.21
		    if (!ok) {
				    THEKERNEL->streams->printf("Error turn on fan.\r\n");		        
			    }
		    	cooldown_delay_counter = -99;
		    } else {
		    	if (cooldown_delay_counter == -77)
		    	{
		    		this->release_fan();
	    			cooldown_delay_counter = -1;
		    	}
		    	if (cooldown_delay_counter == -88 || cooldown_delay_counter == -99) {
		    		cooldown_delay_counter = 0;
		    	} else if (cooldown_delay_counter >= 0) {
		    		cooldown_delay_counter ++;
		    		if (cooldown_delay_counter > temperatureswitch_cooldown_delay) {
		    			this->release_fan();
		    			cooldown_delay_counter = -1;
		    		}
		    	}
			}
		}		
	}
}

// temperature no longer needs the fan: fall back to the G-code requested value (M106 S...) if any, otherwise turn it off
void TemperatureSwitch::release_fan()
{
    struct pad_switch pad;
    bool ok = PublicData::get_value(switch_checksum, this->temperatureswitch_switch_cs, 0, &pad);
    if (ok && pad.manualvalue > 0) {
        pad.state = true;
        pad.value = pad.manualvalue;
        ok = PublicData::set_value(switch_checksum, this->temperatureswitch_switch_cs, state_value_checksum, &pad);
    } else {
        bool switch_state = false;
        ok = PublicData::set_value(switch_checksum, this->temperatureswitch_switch_cs, state_checksum, &switch_state);
    }
    if (!ok) {
        THEKERNEL->streams->printf("Error turn off fan.\r\n");
    }
}

float TemperatureSwitch::get_on_temperature()
{
    if (this->temperatureswitch_curve.empty()) {
        return this->temperatureswitch_threshold_temp;
    }
    return this->temperatureswitch_curve_start_temp;
}

float TemperatureSwitch::get_cooldown_power(float temp)
{
    if (this->temperatureswitch_curve.empty()) {
        return temperatureswitch_cooldown_power_init + (temp - temperatureswitch_threshold_temp) * temperatureswitch_cooldown_power_step;
    }

    // linear interpolation between curve points, clamped to the first and last value
    float pos = (temp - this->temperatureswitch_curve_start_temp) / this->temperatureswitch_curve_step_temp;
    size_t last = this->temperatureswitch_curve.size() - 1;
    if (pos <= 0) {
        return this->temperatureswitch_curve[0];
    }
    if (pos >= last) {
        return this->temperatureswitch_curve[last];
    }
    size_t i = (size_t)pos;
    float frac = pos - i;
    return this->temperatureswitch_curve[i] + (this->temperatureswitch_curve[i + 1] - this->temperatureswitch_curve[i]) * frac;
}

float TemperatureSwitch::get_temperature()
{
    std::vector<struct pad_temperature> controllers;
    bool ok = PublicData::get_value(temperature_control_checksum, poll_controls_checksum, &controllers);
    if (ok) {
        for (auto &c : controllers) {
        	if (c.id == this->module_checksum) {
        		return c.current_temperature;
        	}
        }
    }
    return 50;
}

// Get the highest temperature from the set of temperature controllers
float TemperatureSwitch::get_highest_temperature()
{
    float high_temp = 0.0;

    std::vector<struct pad_temperature> controllers;
    bool ok = PublicData::get_value(temperature_control_checksum, poll_controls_checksum, &controllers);
    if (ok) {
        for (auto &c : controllers) {
            // check if this controller's temp is the highest and save it if so
            if (c.current_temperature > high_temp) {
                high_temp = c.current_temperature;
            }
        }
    }
    return high_temp;
}
