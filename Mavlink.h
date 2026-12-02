/*****************************************************************/
/*    NAME: David Battle                                         */
/*    ORGN: Mission Systems Pty Ltd                              */
/*    (based on pMavlinkConverter by Muthukumaran Chandrasekaran)*/
/*    FILE: Mavlink.h                                            */
/*    DATE: 14 Dec 2018                                          */
/*****************************************************************/
#ifndef Mavlink_HEADER
#define Mavlink_HEADER

#include "MOOS/libMOOS/MOOSLib.h"
#include "MOOS/libMOOSGeodesy/MOOSGeodesy.h"
#include "mavlink.h" // mavlink library
#include <unordered_set>
#include <unordered_map>

class Mavlink : public CMOOSApp
{
 public:
  Mavlink();
  ~Mavlink();

 protected: // Standard MOOSApp functions to overload
  bool OnNewMail(MOOSMSG_LIST &NewMail);
  bool Iterate();
  bool OnConnectToServer();
  bool OnStartUp();

  CMOOSGeodesy m_geodesy;
  bool         m_geo_ok;

  bool m_verbose_output{false};

protected:
    void RegisterVariables();
    void TranslateToMoos(mavlink_message_t* msg);
    void TranslateToMavlink(CMOOSMsg &moos_msg);
    double getCorrectedUnixTimestamp(uint32_t boot_time_ms);
    std::string functionNameFromParamValue(float param_value);

    // autonomia: controllo in GUIDED con setpoint di velocità
    void SendGuidedVelocitySetpoint();
    void SendModeSwitch(uint32_t custom_mode);
    void SendPilotInputKeepalive();


private: // State variables
    unsigned char* m_buf;
    unsigned char* m_buf_tx;
    uint8_t        m_system_id;
    uint8_t        m_component_id;
    uint8_t        m_target_system;
    uint8_t        m_target_component;
    uint8_t        m_coordinate_frame;
    CMOOSMsg       rc_msg;
    bool           send_rc= 0;

    // ultimo stato di MANUAL_CONTROL, così i messaggi MOOS con solo gli assi o
    // solo i bottoni non si azzerano a vicenda i campi del messaggio MAVLink.
    // z=500 è il neutro per ArduSub (non 0 come nello standard MAVLink, vedi
    // translation.cpp)
    int16_t  m_mc_x{0};
    int16_t  m_mc_y{0};
    int16_t  m_mc_z{500};
    int16_t  m_mc_r{0};
    uint16_t m_mc_buttons{0};
    uint16_t m_mc_buttons2{0};

    std::unordered_map<std::string, std::string> m_buttonFunctionTable;

    // autonomia: controllo in GUIDED con setpoint di velocità
    double m_desired_heading{0.0};   // gradi, 0-360, come la bussola
    double m_desired_speed{0.0};     // m/s
    bool   m_desired_heading_set{false};
    bool   m_desired_speed_set{false};
    bool   m_deploy{false};
    bool   m_autonomy_active{false};   // stato del bottone AUTONOMY_ACTIVE

    // variabili MOOS da cui leggere il comando per GUIDED: DESIRED_* dell'helm
    // oppure SA_DESIRED_* di pSharedAutonomy (HEADING_VAR / SPEED_VAR)
    std::string m_heading_var{"DESIRED_HEADING"};
    std::string m_speed_var{"DESIRED_SPEED"};

    // se il setpoint non arriva da più di m_cmd_timeout s (chi lo produce si
    // è fermato) non rimando l'ultimo valore ma passo in MANUAL; 0 = nessun
    // controllo
    double m_cmd_timeout{1.0};
    // modo di ArduSub quando ridò il comando all'operatore (fallback o
    // AUTONOMY OFF): 19 = MANUAL (la quota non è tenuta e il ROV, che
    // galleggia, risale), 2 = ALT_HOLD / DEPTH HOLD (stick come in MANUAL,
    // quota tenuta)
    uint32_t m_fallback_mode{19};

    // corrente simulata (uSimDrift): velocità della corrente (est, nord, m/s)
    // sommata al setpoint in GUIDED, la prua non cambia. Variabili vuote =
    // niente deriva; valore più vecchio di m_drift_timeout s = deriva nulla
    // (uSimDrift fermo)
    std::string m_drift_x_var{""};
    std::string m_drift_y_var{""};
    double m_drift_timeout{1.0};
    double m_drift_x{0.0}, m_drift_y{0.0};
    double m_drift_x_time{0.0}, m_drift_y_time{0.0};
    double m_last_heading_time{0.0};
    double m_last_speed_time{0.0};

    // prua separata (sway): con YAW_VAR vuota la prua è sempre la direzione del
    // moto; un valore più vecchio di m_yaw_timeout s viene ignorato
    std::string m_yaw_var{""};
    double m_yaw_timeout{1.0};
    double m_desired_yaw{0.0};
    double m_desired_yaw_time{0.0};

    // profondità: in GUIDED ArduSub accetta solo velocità su tutti e tre gli
    // assi (non velocità orizzontale più posizione in z), quindi la profondità
    // desiderata diventa vz = k*(desiderata - NAV_DEPTH), limitata a +/-m_vz_max
    // (NED, z positivo verso il basso: più profondo = vz positivo). Con
    // m_depth_var vuota la profondità non è comandata: vz = 0 e ArduSub tiene
    // la quota
    std::string m_depth_var{""};
    double m_desired_depth{0.0};
    bool   m_desired_depth_set{false};
    double m_last_depth_time{0.0};
    double m_nav_depth{0.0};         // NAV_DEPTH, la pubblico io (da GLOBAL_POSITION_INT)
    double m_nav_depth_time{0.0};
    // quota della superficie rispetto alla home di ArduSub (m, positiva in su):
    // NAV_DEPTH = SURFACE_ALT - relative_alt. Sul ROV vero il barometro è
    // tarato in superficie, quindi 0. ArduSub mette la home dove viene armato:
    // armando in superficie basta 0
    double m_surface_alt{0.0};
    // riferimento della profondità: "relative" (default) usa relative_alt,
    // cioè la quota rispetto alla home; "amsl" usa alt, la quota assoluta.
    // In BlueSim la home cambia a ogni avvio (in superficie relative_alt è
    // stata -4.2, 0.85 e 2.08), mentre la quota assoluta del ROV a galla
    // resta 6.69 m: con "amsl" NAV_DEPTH = SURFACE_ALT - alt
    bool   m_depth_from_amsl{false};
    double m_depth_gain{0.5};        // 1/s
    double m_vz_max{0.5};            // m/s
    double m_last_vz{0.0};           // ultimo vz mandato (per il log)

    // prua. Con m_yaw_gain = 0 mando l'angolo da raggiungere: se l'errore
    // supera 5 gradi (MAX_YAW_ERROR, fisso nel firmware) ArduSub smette di
    // inseguirlo e gira a 60 gradi/s, e se l'angolo comandato cambia di
    // continuo (in curva) la prua oscilla di circa 6 gradi. Con m_yaw_gain > 0
    // mando solo la velocità di virata, calcolata qui:
    // r = m_yaw_gain*(desiderata - prua), limitata a +/-m_yaw_rate_max
    double m_yaw_gain{0.0};          // 1/s
    double m_yaw_rate_max{15.0};     // gradi/s
    double m_nav_yaw{0.0};           // rad, da ATTITUDE
    double m_nav_yaw_time{0.0};
    double m_last_yaw_rate{0.0};     // ultima velocità di virata mandata (per il log)
    // true se ho mandato il passaggio a GUIDED, non vuol dire che l'autopilota
    // l'abbia accettato (SET_MODE non ha ACK e qui non leggo la custom_mode
    // dall'HEARTBEAT). Serve per non rimandare SET_MODE a ogni ciclo e per
    // decidere se inoltrare gli assi di MANUAL_CONTROL (translation.cpp).
    // TODO: controllare lo stato vero con HEARTBEAT.custom_mode
    bool   m_guided_engaged{false};

    //param_value -> function
    static const std::unordered_map<int, std::string> m_buttonFunctionNames;

    //tasti da controllare se cambiano stato
    //static const std::unordered_set<std::string> kSpecialKeys;
    
    // System time
    double m_boot_pxunix_offset_ms; // very stable, resets on connect to GPS so should not average/filter
    double m_moosunix_pxunix_offset_s;
    double m_moosunix_pxunix_offset_average_s;
    int m_number_moosunix_pxunix_offset_s_receive{0};
    int m_number_moosunix_pxunix_offset_s_to_ignore{10};
    bool initial_sys_time_received{false};

    // PX4 Data time of arrival
    double m_moosTimePX4DATA{MOOSTime()};

    // Ping sequencing
    uint64_t m_ping_average_us{0};
    int m_number_pings_received{0};
    int m_number_pings_to_ignore{10};
    uint64_t m_ping_max_us{0};
    uint64_t m_ping_min_us{0};

    // Retain index info for debugging
    int next_msg_idx{0};
    // Time average for debugging
    double m_timesync_delay_average_ms;
    int m_number_timesync_receive{0};
    int m_number_timesyncs_to_ignore{10};
    double m_largest_diff{0};
    double m_smallest_diff;
};

#endif
