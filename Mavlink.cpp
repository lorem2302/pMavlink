/*****************************************************************/
/*    NAME: David Battle                                         */
/*    ORGN: Mission Systems Pty Ltd                              */
/*    (based on pMavlinkConverter by Muthukumaran Chandrasekaran)*/
/*    FILE: Mavlink.cpp                                          */
/*    DATE: 14 Dec 2018                                          */
/*****************************************************************/
#include <iterator>
#include <cstring>
#include "MBUtils.h"
#include "Mavlink.h"
#include "translation.h"
#include "math.h"
#include <string>
#include <cctype>

#define BUFFER_LENGTH 279

using namespace std;
void printByteStream(unsigned char * buffer, size_t size, size_t concise_length=0);
void printMavlinkStatus(mavlink_status_t mav_status);
int extractButtonNumber(const std::string& s);

Mavlink::Mavlink()
{
  m_system_id        = 2;
  m_component_id     = 0;
  m_target_system    = 1;
  m_target_component = 1;
  m_coordinate_frame = 7;
  send_rc = 0;
  
  //rc_msg = NULL;

  // Allocate mavlink message buffer
  m_buf = new unsigned char [BUFFER_LENGTH];
  m_buf_tx = new unsigned char [BUFFER_LENGTH];
}

//---------------------------------------------------------
// Destructor

Mavlink::~Mavlink()
{
}

//---------------------------------------------------------
// Procedure: OnNewMail

bool Mavlink::OnNewMail(MOOSMSG_LIST &NewMail)
{
	// Mavlink message structure
	mavlink_message_t mav_msg;
	mavlink_status_t  mav_status;

	MOOSMSG_LIST::iterator p;
	for (p=NewMail.begin(); p!=NewMail.end(); p++) {

		CMOOSMsg &msg = *p;
		string key = msg.GetKey();

		if (key == "MAVLINK_RECEIVE") {
            m_moosTimePX4DATA = msg.GetTime(); // This is the moos time of creation of the px4 serial stream

		    size_t len = p->GetBinaryDataSize();
		    memcpy(m_buf, p->GetBinaryData(), len);

			if (m_verbose_output) {
				std::cout << "m_buf:";
				printByteStream(m_buf, len, 50);
			}

			// Loop through input_buffer and update index of next non-processed byte
			int packet_drops{0}; // when a new packet drop is detected, increment idx
			for (int i = 0; i < len; ++i) {
				//std::cout << "Message # " << std::setw(5) << mav_status.packet_rx_success_count << endl;
                		if (mavlink_parse_char(MAVLINK_COMM_0, m_buf[i], &mav_msg, &mav_status)) {
					if (m_verbose_output) {
						std::cout << "Message # " << std::setw(5) << mav_status.packet_rx_success_count << ": (index=";
						if (next_msg_idx > i) {
							std::cout << "(prev)";
						} else {
							std::cout << "      ";
						}
						std::cout << std::setw(3) << next_msg_idx << "-" << std::setw(3) << i << ",size=";
						if (next_msg_idx > i) {
							std::cout << std::setw(3) << (i + (BUFFER_LENGTH - next_msg_idx)) << ",";
						} else {
							std::cout << std::setw(3) << (i - next_msg_idx) << ",";
						}
						printf("ID %3d, sequence: %3d from component %2d of system %2d)\n", mav_msg.msgid, mav_msg.seq, mav_msg.compid, mav_msg.sysid);
					}
				    TranslateToMoos(&mav_msg);
				    next_msg_idx = i+1;
			    } else if (mav_status.packet_rx_drop_count > packet_drops) {
			        packet_drops = mav_status.packet_rx_drop_count;
			        next_msg_idx = i+1;
					if (m_verbose_output) {
						std::cout << "mavlink status after packet drop detection:" << std::endl;
						printMavlinkStatus(mav_status);
					}
			  }
			}
		} else if ((m_drift_x_var != "") && (key == m_drift_x_var)) {
			m_drift_x = msg.GetDouble();
			m_drift_x_time = MOOSTime();
		} else if ((m_drift_y_var != "") && (key == m_drift_y_var)) {
			m_drift_y = msg.GetDouble();
			m_drift_y_time = MOOSTime();
		} else if ((m_yaw_var != "") && (key == m_yaw_var)) {
			m_desired_yaw = msg.GetDouble();
			m_desired_yaw_time = MOOSTime();
		} else {
      std::cerr << "GOT NET MAIL\n";
      std::cerr << key;
			TranslateToMavlink(msg); //se non è MAVLINK_RECEIVE è da trasmettere
      if (key == "RC_CHAN") {
          send_rc = 1;
          rc_msg = msg;
      }
		}
	}
	return(true);
}

//---------------------------------------------------------
// Procedure: OnConnectToServer

bool Mavlink::OnConnectToServer()
{
	RegisterVariables();

	return(true);
}

//---------------------------------------------------------
// Procedure: Iterate()
//            happens AppTick times per second

bool Mavlink::Iterate()
{
	// check if a rc chan command has been sent
    // send in loop
    //if (send_rc)
    //    TranslateToMavlink(rc_msg);

    // DIAGNOSTICA TEMPORANEA: verifica se Iterate() gira puntuale su AppTick
    Notify("PMAVLINK_ITERATE_TIME", MOOSTime());

    // Autonomia: GUIDED mode + setpoint di velocità, ri-inviato
    // ad ogni Iterate() per restare sotto il timeout di 3s di ArduSub.
    bool depth_cmd = (m_depth_var != "");
    bool autonomy_wanted = m_deploy && m_autonomy_active &&
                           m_desired_heading_set && m_desired_speed_set &&
                           (!depth_cmd || m_desired_depth_set); //se sono stati premuti deploy, autonomy active e sono presenti rif per spd/hdg/dpt

    // Freschezza del comando: chi produce il setpoint (helm o pSharedAutonomy)
    // lo ripubblica a ogni ciclo. Se smette, non rimandiamo all'infinito
    // l'ultimo valore: se eravamo in GUIDED passiamo in FALLBACK_MODE, con lo stesso
    // meccanismo del bottone AUTONOMY OFF (si riparte solo con AUTONOMY ON).
    double now = MOOSTime();
    bool cmd_fresh = (m_cmd_timeout <= 0) ||
        (((now - m_last_heading_time) < m_cmd_timeout) &&
         ((now - m_last_speed_time)   < m_cmd_timeout) &&
         (!depth_cmd || ((now - m_last_depth_time) < m_cmd_timeout))); //il comando di dpt può anche non essere arrivato

    if (autonomy_wanted && !cmd_fresh && m_guided_engaged) { //autonomia attivata + modalità guided + setpoint non aggiornati
        m_autonomy_active = false;
        Notify("AUTONOMY_ACTIVE", "false");
        string vars = m_heading_var + "/" + m_speed_var;
        if (depth_cmd)
            vars += "/" + m_depth_var;
        Notify("PMAVLINK_FALLBACK", "comando scaduto: " + vars +
               " non aggiornati da piu' di " +
               doubleToStringX(m_cmd_timeout, 1) + " s");
    }

    bool autonomy_ready = autonomy_wanted && m_autonomy_active && cmd_fresh; //autonomia attivata + 

    if (autonomy_ready) {
        if (!m_guided_engaged) {
            SendModeSwitch(4);   // GUIDED
            m_guided_engaged = true;
        }
        SendGuidedVelocitySetpoint(); //setpoint con spd/hdg/dpt e yaw_rate

        // ArduSub disarma se non riceve un MANUAL_CONTROL (o RC override)
        // entro FS_PILOT_TIMEOUT (default 3s), qualunque sia la modalità
        // di volo - non solo in MANUAL. Dato che qui sospendiamo
        // deliberatamente l'inoltro degli assi del joystick (sotto, in
        // translation.cpp), mandiamo un "battito" con assi non validi
        // solo per tenere vivo quel timer, senza influenzare il controllo.
        SendPilotInputKeepalive();
    }
    else if (m_guided_engaged) { //condizioni per autonomia non verificate ma ArduSub è in modlità GUIDED
        // passaggio di consegna esplicito all'operatore: MANUAL o, con
        // FALLBACK_MODE = 2, DEPTH HOLD (17/11/2026: in MANUAL il ROV, a
        // galleggiamento positivo, risaliva mentre l'operatore prendeva il
        // comando; ora la risalita e' una sua scelta)
        SendModeSwitch(m_fallback_mode);
        m_guided_engaged = false;
    }

    return(true);
}

//---------------------------------------------------------
// Procedure: OnStartUp()
//            happens before connection is open

bool Mavlink::OnStartUp()
{
    SetAppFreq(20);
    // REGULAR_ITERATE_AND_COMMS_DRIVEN_MAIL va in starvation quando la mail
    // arriva più veloce dell'AppTick (qui: MANUAL_CONTROL a 20Hz da uJoystick):
    // MOOSApp::SleepAsRequired() aggiorna m_dfLastRunTime ad ogni passaggio
    // del loop anche se Iterate() non viene chiamato, quindi con mail
    // continua Iterate() non viene MAI più eseguito (verificato con strace:
    // gap di 1-20s, in alcuni casi blocco permanente). REGULAR_ITERATE_AND_MAIL
    // forza sempre lo sleep prima di ogni ciclo, garantendo Iterate() puntuale.
    SetIterateMode(REGULAR_ITERATE_AND_MAIL);


  list<string> sParams;
  m_MissionReader.EnableVerbatimQuoting(false);
  if(m_MissionReader.GetConfiguration(GetAppName(), sParams)) {
    list<string>::iterator p;
    for(p=sParams.begin(); p!=sParams.end(); p++) {
      string original_line = *p;
      string param = stripBlankEnds(toupper(biteString(*p, '=')));
      string value = stripBlankEnds(*p);
      double dval  = atof(value.c_str());

      if(param == "SYS_ID") {
        m_system_id = dval;
      }
      else if(param == "COMP_ID") {
        m_component_id = dval;
      }
      else if(param == "TARGET_SYS") {
        m_target_system = dval;
      }
      else if(param == "TARGET_COMP") {
        m_target_component = dval;
      }
      else if(param == "HEADING_VAR") {
        if(value != "")
          m_heading_var = value;
      }
      else if(param == "SPEED_VAR") {
        if(value != "")
          m_speed_var = value;
      }
      else if(param == "CMD_TIMEOUT") {
        if(dval >= 0)
          m_cmd_timeout = dval;
      }
      else if(param == "DRIFT_X_VAR") {
        m_drift_x_var = value;
      }
      else if(param == "DRIFT_Y_VAR") {
        m_drift_y_var = value;
      }
      else if(param == "YAW_VAR") {
        m_yaw_var = value;
      }
      else if(param == "FALLBACK_MODE") {   // 19 MANUAL, 2 ALT_HOLD (DEPTH HOLD), 0 STABILIZE
        if((value == "19") || (value == "2") || (value == "0"))
          m_fallback_mode = (uint32_t)dval;
        else
          MOOSTrace("pMavlink: FALLBACK_MODE ammessi 19 (MANUAL), 2 (ALT_HOLD), 0 (STABILIZE); resta %u\n", m_fallback_mode);
      }
      else if(param == "YAW_TIMEOUT") {
        if(dval > 0)
          m_yaw_timeout = dval;
      }
      else if(param == "DRIFT_TIMEOUT") {
        if(dval > 0)
          m_drift_timeout = dval;
      }
      else if(param == "DEPTH_VAR") {
        m_depth_var = value;
      }
      else if(param == "SURFACE_ALT") {
        m_surface_alt = dval;
      }
      else if(param == "DEPTH_REFERENCE") {
        m_depth_from_amsl = (tolower(value) == "amsl");
      }
      else if(param == "DEPTH_GAIN") {
        if(dval > 0)
          m_depth_gain = dval;
      }
      else if(param == "VZ_MAX") {
        if(dval > 0)
          m_vz_max = dval;
      }
      else if(param == "YAW_GAIN") {
        if(dval >= 0)
          m_yaw_gain = dval;
      }
      else if(param == "YAW_RATE_MAX") {
        if(dval > 0)
          m_yaw_rate_max = dval;
      } else if(param == "VERBOSE_OUTPUT") {
        value = toupper(value);
        if (value == "ON" || value == "TRUE") {
        	m_verbose_output = true;
        } else if (value == "OFF" || value == "FALSE") {
        	m_verbose_output = false;
        }
      }
    }
  }

  // look for latitude, longitude global variables
  double latOrigin, longOrigin;

  if(!m_MissionReader.GetValue("LatOrigin", latOrigin)) {

    MOOSTrace("pGridViewer: LatOrigin not set in *.moos file.\n");
    m_geo_ok = false;
  }
  else if(!m_MissionReader.GetValue("LongOrigin", longOrigin)) {

    MOOSTrace("pGridViewer: LongOrigin not set in *.moos file\n");
    m_geo_ok = false;
  }
  else {

    m_geo_ok = true;

    // initialize m_geodesy
    if(!m_geodesy.Initialise(latOrigin, longOrigin)) {
      MOOSTrace("pGridViewer: Geodesy init failed.\n");
      m_geo_ok = false;
    }
  }

  m_buttonFunctionTable = {
    {"arm", "BTN6_FUNCTION"},
    {"disarm", "BTN4_FUNCTION"}
  };

  RegisterVariables();
  return(true);
}

//---------------------------------------------------------
// Procedure: RegisterVariables

void Mavlink::RegisterVariables() {
  Register(m_speed_var,0.0);
  Register(m_heading_var,0.0);
  if(m_depth_var != "")
    Register(m_depth_var,0.0);
  Register("DESIRED_SETPOINT",0.0);
  Register("MAVLINK_RECEIVE",0.0);
  Register("RC_CHAN",0.0);
  Register("MANUAL_CONTROL",0.0);
  Register("arm",0.0);
  Register("disarm",0.0);
  Register("DEPLOY",0.0);
  Register("AUTONOMY_ACTIVE",0.0);

  /*
  Register("arm",0.0);
  Register("disarm",0.0);
  Register("roll_pitch_toggle",0.0);
  Register("mount_tilt_down",0.0);
  Register("mount_tilt_up",0.0);
  Register("mount_tilt_center",0.0);
  Register("ToggleInputHold",0.0);
  Register("shift",0.0);
  Register("mode_depth_hold",0.0);
  Register("mode_manual",0.0);
  Register("mode_stabilize",0.0);
  Register("gain_inc",0.0);
  Register("lights1_dimmer",0.0);
  Register("lights1_brighter",0.0);
  Register("gain_dec",0.0);
  Register("trim_pitch_inc",0.0);
  Register("trim_pitch_dec",0.0);
  Register("trim_roll_inc",0.0);
  Register("trim_roll_dec",0.0);
  Register("mount_center",0.0);
  */

  Register("BUTTONS", 0.0);

  Register("PARAM_REQUEST_LIST",0.0);
  if(m_drift_x_var != "")
    Register(m_drift_x_var,0.0);
  if(m_drift_y_var != "")
    Register(m_drift_y_var,0.0);
  if(m_yaw_var != "")
    Register(m_yaw_var,0.0);
}

//---------------------------------------------------------
// Procedure: SendGuidedVelocitySetpoint()
//   Purpose: Traduce DESIRED_HEADING/DESIRED_SPEED in un setpoint di
//            velocità+yaw MAVLink (SET_POSITION_TARGET_LOCAL_NED),
//            valido solo in GUIDED mode su ArduSub.

void Mavlink::SendGuidedVelocitySetpoint()
{
  double heading_rad = m_desired_heading * M_PI / 180.0; //desired heading in rad
  float vx = (float)(m_desired_speed * cos(heading_rad));
  float vy = (float)(m_desired_speed * sin(heading_rad));

  // Corrente simulata: NED, vx nord e vy est. Solo la velocita': la prua
  // (yaw_rate piu' sotto) resta quella comandata.
  double now_drift = MOOSTime();
  double dn = 0, de = 0;
  if((m_drift_y_var != "") && ((now_drift - m_drift_y_time) < m_drift_timeout))
    dn = m_drift_y;
  if((m_drift_x_var != "") && ((now_drift - m_drift_x_time) < m_drift_timeout))
    de = m_drift_x;
  vx += (float)dn;
  vy += (float)de;
  Notify("PMAVLINK_DRIFT_N", dn);
  Notify("PMAVLINK_DRIFT_E", de);

  // Profondita': vz proporzionale all'errore, limitato. Senza NAV_DEPTH
  // recente (2 s) vz = 0: ArduSub tiene la quota attuale.
  float vz = 0.0f;
  if((m_depth_var != "") && m_desired_depth_set &&
     ((MOOSTime() - m_nav_depth_time) < 2.0)) {
    double v = m_depth_gain * (m_desired_depth - m_nav_depth);
    if(v >  m_vz_max) v =  m_vz_max;
    if(v < -m_vz_max) v = -m_vz_max;
    vz = (float)v;
  }
  m_last_vz = vz;
  Notify("PMAVLINK_VZ", (double)vz);

  // Prua separata dalla direzione del moto (sway, punto 5): se YAW_VAR e'
  // aggiornata da meno di YAW_TIMEOUT s il ROV punta li' e si muove lungo
  // DESIRED_HEADING; altrimenti prua = direzione del moto, come prima.
  double yaw_deg = m_desired_heading;
  if((m_yaw_var != "") && ((MOOSTime() - m_desired_yaw_time) < m_yaw_timeout))
    yaw_deg = m_desired_yaw;
  double yaw_rad = yaw_deg * M_PI / 180.0;
  Notify("PMAVLINK_YAW_CMD", yaw_deg);

  // Prua: velocita' di virata calcolata qui (YAW_GAIN > 0, ATTITUDE recente)
  // oppure prua da raggiungere, come prima.
  uint16_t type_mask = MAVLINK_MSG_SET_POSITION_TARGET_LOCAL_NED_VELOCITY_YAW;
  float yaw_rate = 0.0f;
  if((m_yaw_gain > 0) && ((MOOSTime() - m_nav_yaw_time) < 1.0)) {
    double err = fmod(yaw_deg - m_nav_yaw * 180.0 / M_PI, 360.0);
    if(err >  180) err -= 360; //angolo errore in [-180,+180]
    if(err < -180) err += 360;
    double r = m_yaw_gain * err;
    if(r >  m_yaw_rate_max) r =  m_yaw_rate_max; //saturazione
    if(r < -m_yaw_rate_max) r = -m_yaw_rate_max;
    m_last_yaw_rate = r;
    Notify("PMAVLINK_YAW_RATE", r);
    yaw_rate = (float)(r * M_PI / 180.0);
    type_mask = MAVLINK_MSG_SET_POSITION_TARGET_LOCAL_NED_VELOCITY_YAW_RATE;
  }

  mavlink_message_t mav_msg;
  uint32_t time_boot_ms = (uint32_t)(MOOSTime() * 1000.0);

  mavlink_msg_set_position_target_local_ned_pack(
      m_system_id, m_component_id, &mav_msg,
      time_boot_ms, m_target_system, m_target_component,
      MAV_FRAME_LOCAL_NED, type_mask,
      0, 0, 0, vx, vy, vz, 0, 0, 0, (float)yaw_rad, yaw_rate);

  unsigned len = mavlink_msg_to_send_buffer(m_buf_tx, &mav_msg);
  Notify("MAVLINK_TRANSMIT", m_buf_tx, len);
}

//---------------------------------------------------------
// Procedure: SendModeSwitch()
//   Purpose: Invia un comando SET_MODE per cambiare la custom_mode
//            di ArduSub (es. 4=GUIDED, 19=MANUAL).

void Mavlink::SendModeSwitch(uint32_t custom_mode)
{
  mavlink_message_t mav_msg;
  mavlink_msg_set_mode_pack(m_system_id, m_component_id, &mav_msg,
                             m_target_system, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, custom_mode);
  unsigned len = mavlink_msg_to_send_buffer(m_buf_tx, &mav_msg);
  Notify("MAVLINK_TRANSMIT", m_buf_tx, len);
}

//---------------------------------------------------------
// Procedure: SendPilotInputKeepalive()
//   Purpose: Manda un MANUAL_CONTROL con assi neutri - serve solo a far
//            vedere ad ArduSub un "battito" di pilot input (aggiorna
//            last_pilot_input_ms lato firmware) senza influenzare il
//            controllo, per non far scattare il failsafe FS_PILOT_INPUT
//            (disarma dopo FS_PILOT_TIMEOUT senza input, di default 3s,
//            indipendentemente dalla modalità di volo) mentre siamo in
//            GUIDED e sospendiamo apposta l'inoltro degli assi reali.
//            ATTENZIONE: ArduSub NON implementa la convenzione MAVLink
//            "INT16_MAX = asse non valido" (transform_manual_control_to
//            _rc_override non la controlla) - mandarla manda una
//            deflessione MASSIMA (satura a 1900), non un "ignora". Il
//            vero neutro per ArduSub è x=y=r=0, z=500 (convenzione
//            specifica del Sub per il throttle, vedi translation.cpp).

void Mavlink::SendPilotInputKeepalive()
{
  mavlink_message_t mav_msg;
  uint16_t length = mavlink_msg_manual_control_pack(m_system_id, m_component_id, &mav_msg,
                         m_target_system,
                         0, 0, 500, 0, // x,y,z,r neutri (z=500 per ArduSub)
                         0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0); // buttons,buttons2,ext,s,t,aux1-6
  unsigned len = mavlink_msg_to_send_buffer(m_buf_tx, &mav_msg);
  Notify("MAVLINK_TRANSMIT", m_buf_tx, len);
}

void printByteStream(unsigned char * buffer, size_t size, size_t concise_length) {
	char fill_char{'?'};
	size_t end_first_chunk{size};
	size_t start_end_chunk{size};
	if (concise_length > 0 && concise_length < size/2) {
		end_first_chunk = concise_length;
		start_end_chunk = size - concise_length;
	}
	for (size_t i = 0; i < end_first_chunk; ++i) {
		std::cout << "|" <<
		std::hex <<           // output in hex
		std::setw(2) <<       // each byte prints as two characters
		std::setfill(fill_char) <<  // fill with 0 if not enough characters
		static_cast<unsigned int>(buffer[i]);
	}
	if (concise_length > 0 && concise_length < size/2) {
		std::cout << "| ... ";
	}
	for (size_t i = start_end_chunk; i < size; ++i) {
		std::cout << "|" <<
		std::hex <<           // output in hex
		std::setw(2) <<       // each byte prints as two characters
		std::setfill(fill_char) <<  // fill with 0 if not enough characters
		static_cast<unsigned int>(buffer[i]);
	}
	if (size != 0) {
		std::cout << "|";
	}
	// reset iostream properties and print a new line
	std::cout << std::dec << std::setw(0) << std::setfill(' ') << std::endl;
}

void printMavlinkStatus(mavlink_status_t mav_status) {
	std::cout << "mavlink_status_t:"															<< std::endl;
	std::cout << "\tbuffer_overrun = "          << unsigned(mav_status.buffer_overrun)			<< std::endl;
	std::cout << "\tcurrent_rx_seq = "          << unsigned(mav_status.current_rx_seq)			<< std::endl;
	std::cout << "\tcurrent_tx_seq = "          << unsigned(mav_status.current_tx_seq)			<< std::endl;
	// std::cout << "\tflags = "                   << unsigned(mav_status.flags)					<< std::endl;
	std::cout << "\tmsg_received = "            << unsigned(mav_status.msg_received)			<< std::endl;
	std::cout << "\tpacket_idx = "              << unsigned(mav_status.packet_idx)				<< std::endl;
	std::cout << "\tpacket_rx_drop_count = "    << unsigned(mav_status.packet_rx_drop_count)	<< std::endl;
	std::cout << "\tpacket_rx_success_count = " << unsigned(mav_status.packet_rx_success_count)	<< std::endl;
	std::cout << "\tparse_error = "             << unsigned(mav_status.parse_error)				<< std::endl;
	std::cout << "\tparse_state = "             << mav_status.parse_state               		<< std::endl;
	// std::cout << "\tsignature_wait = "          << unsigned(mav_status.signature_wait)			<< std::endl;
	std::cout << "\tsigning = "                 << "struct __mavlink_signing *"					<< std::endl;
	std::cout << "\tsigning_streams = "         << "struct __mavlink_signing_streams *"			<< std::endl;
}

//estrazione del numero del tasto dal nome "BTNxx_FUNCTION"
int extractButtonNumber(const std::string& s) {
    size_t start = 3;  // dopo "BTN" (3 caratteri)
    size_t end = start;

    while (end < s.size() && std::isdigit(static_cast<unsigned char>(s[end]))) {
        ++end;
    }

    return std::stoi(s.substr(start, end - start));
}

// tabelle di lookup

//const std::unordered_set<std::string> Mavlink::kSpecialKeys = {"arm", "disarm", "roll_pitch_toggle", "mount_tilt_down", "mount_tilt_up", "mount_tilt_center", "ToggleInputHold", "shift", "mode_depth_hold", "mode_manual", "mode_stabilize", "gain_inc", "lights1_dimmer", "lights1_brighter", "gain_dec", "trim_pitch_inc", "trim_pitch_dec", "trim_roll_inc", "trim_roll_dec", "mount_center"};

const std::unordered_map<int, std::string> Mavlink::m_buttonFunctionNames = {
    {0,   "Disabled"},
    {1,   "shift"},
    {2,   "arm_toggle"},
    {3,   "arm"},
    {4,   "disarm"},
    {5,   "mode_manual"},
    {6,   "mode_stabilize"},
    {7,   "mode_depth_hold"},
    {8,   "mode_poshold"},
    {9,   "mode_auto"},
    {10,  "mode_circle"},
    {11,  "mode_guided"},
    {12,  "mode_acro"},
    {13,  "mode_surftrak"},
    {21,  "mount_center"},
    {22,  "mount_tilt_up"},
    {23,  "mount_tilt_down"},
    {24,  "camera_trigger"},
    {25,  "camera_source_toggle"},
    {26,  "mount_pan_right"},
    {27,  "mount_pan_left"},
    {31,  "lights1_cycle"},
    {32,  "lights1_brighter"},
    {33,  "lights1_dimmer"},
    {34,  "lights2_cycle"},
    {35,  "lights2_brighter"},
    {36,  "lights2_dimmer"},
    {41,  "gain_toggle"},
    {42,  "gain_inc"},
    {43,  "gain_dec"},
    {44,  "trim_roll_inc"},
    {45,  "trim_roll_dec"},
    {46,  "trim_pitch_inc"},
    {47,  "trim_pitch_dec"},
    {48,  "input_hold_set"},
    {49,  "roll_pitch_toggle"},
    {51,  "relay_1_on"},
    {52,  "relay_1_off"},
    {53,  "relay_1_toggle"},
    {54,  "relay_2_on"},
    {55,  "relay_2_off"},
    {56,  "relay_2_toggle"},
    {57,  "relay_3_on"},
    {58,  "relay_3_off"},
    {59,  "relay_3_toggle"},
    {61,  "actuator_1_inc"},
    {62,  "actuator_1_dec"},
    {63,  "actuator_1_min"},
    {64,  "actuator_1_max"},
    {65,  "actuator_1_center"},
    {66,  "actuator_2_inc"},
    {67,  "actuator_2_dec"},
    {68,  "actuator_2_min"},
    {69,  "actuator_2_max"},
    {70,  "actuator_2_center"},
    {71,  "actuator_3_inc"},
    {72,  "actuator_3_dec"},
    {73,  "actuator_3_min"},
    {74,  "actuator_3_max"},
    {75,  "actuator_3_center"},
    {76,  "actuator_1_min_momentary"},
    {77,  "actuator_1_max_momentary"},
    {78,  "actuator_1_min_toggle"},
    {79,  "actuator_1_max_toggle"},
    {80,  "actuator_2_min_momentary"},
    {81,  "actuator_2_max_momentary"},
    {82,  "actuator_2_min_toggle"},
    {83,  "actuator_2_max_toggle"},
    {84,  "actuator_3_min_momentary"},
    {85,  "actuator_3_max_momentary"},
    {86,  "actuator_3_min_toggle"},
    {87,  "actuator_3_max_toggle"},
    {91,  "custom_1"},
    {92,  "custom_2"},
    {93,  "custom_3"},
    {94,  "custom_4"},
    {95,  "custom_5"},
    {96,  "custom_6"},
    {101, "relay_4_on"},
    {102, "relay_4_off"},
    {103, "relay_4_toggle"},
    {104, "relay_1_momentary"},
    {105, "relay_2_momentary"},
    {106, "relay_3_momentary"},
    {107, "relay_4_momentary"},
    {108, "script_1"},
    {109, "script_2"},
    {110, "script_3"},
    {111, "script_4"},
    {112, "actuator_4_min"},
    {113, "actuator_4_max"},
    {114, "actuator_4_center"},
    {115, "actuator_4_inc"},
    {116, "actuator_4_dec"},
    {117, "actuator_4_min_momentary"},
    {118, "actuator_4_max_momentary"},
    {119, "actuator_4_min_toggle"},
    {120, "actuator_4_max_toggle"},
    {121, "actuator_5_min"},
    {122, "actuator_5_max"},
    {123, "actuator_5_center"},
    {124, "actuator_5_inc"},
    {125, "actuator_5_dec"},
    {126, "actuator_5_min_momentary"},
    {127, "actuator_5_max_momentary"},
    {128, "actuator_5_min_toggle"},
    {129, "actuator_5_max_toggle"},
    {130, "actuator_6_min"},
    {131, "actuator_6_max"},
    {132, "actuator_6_center"},
    {133, "actuator_6_inc"},
    {134, "actuator_6_dec"},
    {135, "actuator_6_min_momentary"},
    {136, "actuator_6_max_momentary"},
    {137, "actuator_6_min_toggle"},
    {138, "actuator_6_max_toggle"}
};