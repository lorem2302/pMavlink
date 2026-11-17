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

    // Autonomia (Opzione B: controllo in GUIDED mode via setpoint di velocità)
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

    // Last known MANUAL_CONTROL state, so axis-only and button-only MOOS
    // messages don't zero out each other's fields in the MAVLink message.
    // z=500 è il neutro per ArduSub (non 0 come la spec generica MAVLink -
    // vedi il commento in translation.cpp dove viene impostato).
    int16_t  m_mc_x{0};
    int16_t  m_mc_y{0};
    int16_t  m_mc_z{500};
    int16_t  m_mc_r{0};
    uint16_t m_mc_buttons{0};
    uint16_t m_mc_buttons2{0};

    std::unordered_map<std::string, std::string> m_buttonFunctionTable;

    // Autonomia (Opzione B: controllo in GUIDED mode via setpoint di velocità)
    double m_desired_heading{0.0};   // gradi, 0-360, bussola
    double m_desired_speed{0.0};     // m/s
    bool   m_desired_heading_set{false};
    bool   m_desired_speed_set{false};
    bool   m_deploy{false};
    bool   m_autonomy_active{false};   // stato del bottone AUTONOMY_ACTIVE

    // Da quale variabile MOOS leggere il comando da inviare in GUIDED.
    // Blending interno: DESIRED_* dell'helm. Blending esterno: SA_DESIRED_*
    // di pSharedAutonomy. Configurabili (HEADING_VAR / SPEED_VAR).
    std::string m_heading_var{"DESIRED_HEADING"};
    std::string m_speed_var{"DESIRED_SPEED"};

    // Freschezza del comando: se il setpoint non viene aggiornato da più di
    // m_cmd_timeout secondi (chi lo produce si è fermato), pMavlink non
    // continua a rimandare l'ultimo valore all'infinito ma passa in MANUAL.
    // 0 = controllo disattivato.
    double m_cmd_timeout{1.0};
    // Modo di ArduSub al passaggio di consegna (fallback o AUTONOMY OFF):
    // 19 = MANUAL (quota non tenuta: con galleggiamento positivo il ROV
    // risale), 2 = ALT_HOLD / DEPTH HOLD (stick come in MANUAL, quota tenuta)
    uint32_t m_fallback_mode{19};

    // Corrente simulata (uSimDrift): velocita' della corrente (est, nord,
    // m/s) sommata al setpoint di velocita' in GUIDED, la prua non cambia.
    // Variabili vuote = nessuna deriva. Valore piu' vecchio di
    // m_drift_timeout s = deriva nulla (uSimDrift fermo).
    std::string m_drift_x_var{""};
    std::string m_drift_y_var{""};
    double m_drift_timeout{1.0};
    double m_drift_x{0.0}, m_drift_y{0.0};
    double m_drift_x_time{0.0}, m_drift_y_time{0.0};
    double m_last_heading_time{0.0};
    double m_last_speed_time{0.0};

    // Prua separata (sway, punto 5): YAW_VAR vuota = prua sempre uguale alla
    // direzione del moto. Valore piu' vecchio di m_yaw_timeout s = ignorato.
    std::string m_yaw_var{""};
    double m_yaw_timeout{1.0};
    double m_desired_yaw{0.0};
    double m_desired_yaw_time{0.0};

    // Profondita' (passo 8). In GUIDED ArduSub accetta solo velocita' su
    // tutti e tre gli assi (non velocita' in orizzontale + posizione in z):
    // la profondita' desiderata diventa vz = k·(desiderata − NAV_DEPTH),
    // limitata a ±m_vz_max (NED: z positivo verso il basso, quindi piu'
    // profondo → vz positivo). m_depth_var vuota = profondita' non
    // comandata: vz = 0, ArduSub mantiene la quota attuale.
    std::string m_depth_var{""};
    double m_desired_depth{0.0};
    bool   m_desired_depth_set{false};
    double m_last_depth_time{0.0};
    double m_nav_depth{0.0};         // NAV_DEPTH pubblicata da noi (GLOBAL_POSITION_INT)
    double m_nav_depth_time{0.0};
    // Quota della superficie rispetto alla home di ArduSub (m, positiva in
    // su): NAV_DEPTH = SURFACE_ALT − relative_alt. ROV reale: barometro
    // tarato in superficie, 0. ArduSub sposta la home dove viene armato:
    // armando in superficie basta 0 (prima di armare BlueSim da 5.55).
    double m_surface_alt{0.0};
    // Riferimento della profondita': "relative" (default) = relative_alt,
    // quota rispetto alla home di ArduSub; "amsl" = alt, quota assoluta.
    // In BlueSim la home cambia a ogni avvio (in superficie relative_alt
    // valeva -4.2, 0.85, 2.08 in tre prove), la quota assoluta del ROV a galla
    // no (6.69 m): con "amsl" NAV_DEPTH = SURFACE_ALT - alt.
    bool   m_depth_from_amsl{false};
    double m_depth_gain{0.5};        // 1/s
    double m_vz_max{0.5};            // m/s
    double m_last_vz{0.0};           // ultimo vz inviato (log)

    // Prua. Con m_yaw_gain = 0 si invia la prua da raggiungere: ArduSub, se
    // l'errore supera 5° (MAX_YAW_ERROR, costante di compilazione), smette
    // di inseguire l'angolo e ruota a 60°/s fissi, e quando la prua
    // comandata cambia di continuo (giri) la prua ondula di ±6°. Con
    // m_yaw_gain > 0 si invia solo la velocita' di virata, calcolata qui:
    // r = m_yaw_gain·(desiderata − prua), limitata a ±m_yaw_rate_max.
    double m_yaw_gain{0.0};          // 1/s
    double m_yaw_rate_max{15.0};     // °/s
    double m_nav_yaw{0.0};           // rad, da ATTITUDE
    double m_nav_yaw_time{0.0};
    double m_last_yaw_rate{0.0};     // ultima velocita' di virata inviata (log)
    // true se ABBIAMO INVIATO il passaggio a GUIDED - non è una conferma
    // che l'autopilota lo abbia accettato (SET_MODE non ha ACK, e non
    // leggiamo custom_mode da HEARTBEAT per verificarlo). Usato sia per
    // evitare di rimandare SET_MODE ogni ciclo, sia per decidere se
    // inoltrare gli assi di MANUAL_CONTROL al veicolo (translation.cpp).
    // TODO: confermare lo stato reale leggendo HEARTBEAT.custom_mode,
    // invece di fidarsi solo dell'intenzione di averlo inviato.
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
