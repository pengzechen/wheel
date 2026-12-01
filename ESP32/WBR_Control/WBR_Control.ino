#ifndef MPU6050_STANDALONE_TEST
#define MPU6050_STANDALONE_TEST 0
#endif
#ifndef WHEEL_MOTOR_STANDALONE_TEST
#define WHEEL_MOTOR_STANDALONE_TEST 0
#endif
#ifndef WHEEL_MOTOR_SOURCE_HARDWARE_TEST
#define WHEEL_MOTOR_SOURCE_HARDWARE_TEST 0
#endif
#ifndef HIP_SERVO_STANDALONE_TEST
#define HIP_SERVO_STANDALONE_TEST 0
#endif
#ifndef HIP_SERVO_MPU6050_COMBINED_TEST
#define HIP_SERVO_MPU6050_COMBINED_TEST 0
#endif

#if MPU6050_STANDALONE_TEST
#include "testmpu.h"
#elif WHEEL_MOTOR_SOURCE_HARDWARE_TEST
#include "testMG0.h"
#elif HIP_SERVO_MPU6050_COMBINED_TEST
#include "test.h"
#elif HIP_SERVO_STANDALONE_TEST
#include "testHR.h"
#elif WHEEL_MOTOR_STANDALONE_TEST
#include "testMG.h"
#else

#include "Params.h"
#include "Receiver.h"
#include "HRController.h"
#include "VYBController.h"
#include "MGServo.h"
#include "IMU.h"
#include "POL.h"
#include "EKF.h"
#include "CompenFilter.h"
#include "Logger.h"
#include "Timer.h"

#if USE_WIFI_CONTROL
#include <WiFi.h>
#endif


// 初始化属性、接收器和控制器
const Properties properties = createDefaultProperties();
POL Pol(properties);
HardwareSerial motor1Serial(1);
HardwareSerial motor2Serial(2);
MGServo ServoLW(1, motor1Serial, true);
MGServo ServoRW(2, motor2Serial, true);
Receiver receiver(Serial2);
IMU MPU6050;

HRController HR_controller;
VYBController VYB_controller(ServoRW, ServoLW);
EKF Estimator(Pol);
// CompenFilter Estimator(properties);

Logger WIFI_Logger(ssid, password);
#if USE_WIFI_CONTROL
WiFiServer control_server(80);
bool control_server_started = false;
#endif

Eigen::Matrix<float, 4, 1> x = Eigen::Matrix<float, 4, 1>::Zero();
Eigen::Matrix<float, 4, 1> x_d = Eigen::Matrix<float, 4, 1>::Zero();
Eigen::Matrix<float, 2, 1> u_prev = Eigen::Matrix<float, 2, 1>::Zero();
Eigen::Matrix<float, 2, 1> u = Eigen::Matrix<float, 2, 1>::Zero();
Eigen::Matrix<float, 8, 1> z = Eigen::Matrix<float, 8, 1>::Zero();
Eigen::Matrix<float, 2, 1> iq_vec = Eigen::Matrix<float, 2, 1>::Zero();

int i = 0;
Timer log_timer(Timer::TimerType::Millis);
Timer sampling_timer(Timer::TimerType::Millis);
Timer temp_timer(Timer::TimerType::Millis);
// Standing height that the inverse kinematics maps to theta_hips = 0, i.e.
// the level pose LH 90 deg / RH 85 deg. HEIGHT_MAX (0.20 m) would drive the
// hip servos onto their mechanical limits.
float h_d = 0.0866f, phi_d = 0;
// Equilibrium-angle trim: shifts the pitch reference so the robot balances
// upright instead of holding a lean. Set it from 'diag' (see below).
float theta_trim = 0.0f;  // rad
float v_d = 0, dpsi_d = 0;
bool serial_run_enabled = false;
bool compute_only_enabled = false;
bool serial_reset_requested = false;
bool diagnostic_output_enabled = false;
bool imu_read_ok = false;
bool motor_rw_read_ok = false;
bool motor_lw_read_ok = false;
uint32_t last_diagnostic_ms = 0;
String serial_command;

void serialPrintStates();
void printDiagnosticSnapshot(bool refresh_measurements);
void updateWiFiControl();

void printSerialControlHelp() {
  Serial0.println("Commands: run, stop, reset, h <0.07..0.20>, v <-1..1>, yaw <-1..1>");
  Serial0.println("          trim <deg>, trim+, trim-   (pitch reference offset)");
  Serial0.println("          vgain <x>                  (velocity feedback scale, default 1.0)");
  Serial0.println("          status, diag, diag on/off, control on/off, help");
}

void handleSerialControlCommand(String command) {
  command.trim();
  if (command.isEmpty()) return;
  if (command.equalsIgnoreCase("run")) {
    compute_only_enabled = false;
    serial_run_enabled = true;
    Serial0.println("[CONTROL] RUN enabled");
  } else if (command.equalsIgnoreCase("stop")) {
    serial_run_enabled = false;
    compute_only_enabled = false;
    v_d = 0;
    dpsi_d = 0;
    ServoLW.sendTorqueControlCommand(0);
    ServoRW.sendTorqueControlCommand(0);
    Serial0.println("[CONTROL] STOP: wheel torque is zero");
  } else if (command.equalsIgnoreCase("reset")) {
    serial_reset_requested = true;
  } else if (command.equalsIgnoreCase("control on")) {
    serial_run_enabled = false;
    compute_only_enabled = true;
    ServoLW.sendTorqueControlCommand(0);
    ServoRW.sendTorqueControlCommand(0);
    Serial0.println("[CONTROL] COMPUTE ONLY: actuator output disabled");
  } else if (command.equalsIgnoreCase("control off")) {
    compute_only_enabled = false;
    Serial0.println("[CONTROL] compute-only mode disabled");
  } else if (command.equalsIgnoreCase("diag")) {
    printDiagnosticSnapshot(true);
  } else if (command.equalsIgnoreCase("diag on")) {
    diagnostic_output_enabled = true;
    Serial0.println("[DIAG] continuous output ON (1 Hz)");
  } else if (command.equalsIgnoreCase("diag off")) {
    diagnostic_output_enabled = false;
    Serial0.println("[DIAG] continuous output OFF");
  } else if (command.equalsIgnoreCase("status")) {
    Serial0.printf("run=%s compute_only=%s h=%.3f m v=%.3f m/s yaw=%.3f rad/s trim=%+.2f deg\n",
                   serial_run_enabled ? "ON" : "OFF",
                   compute_only_enabled ? "ON" : "OFF", h_d, v_d, dpsi_d,
                   theta_trim * 180.0f / M_PI);
  } else if (command.equalsIgnoreCase("help") || command == "?") {
    printSerialControlHelp();
  } else {
    float value = 0.0f;
    if (sscanf(command.c_str(), "h %f", &value) == 1) {
      h_d = constrain(value, HEIGHT_MIN, HEIGHT_MAX);
      Serial0.printf("[CONTROL] height=%.3f m\n", h_d);
    } else if (sscanf(command.c_str(), "v %f", &value) == 1) {
      v_d = constrain(value, -VEL_MAX, VEL_MAX);
      Serial0.printf("[CONTROL] velocity=%.3f m/s\n", v_d);
    } else if (sscanf(command.c_str(), "vgain %f", &value) == 1) {
      VYB_controller.vel_gain_scale = constrain(value, 0.0f, 10.0f);
      Serial0.printf("[CONTROL] velocity gain x%.2f\n", VYB_controller.vel_gain_scale);
    } else if (sscanf(command.c_str(), "trim %f", &value) == 1) {
      theta_trim = constrain(value, -10.0f, 10.0f) * M_PI / 180.0f;
      Serial0.printf("[CONTROL] trim=%+.2f deg\n", theta_trim * 180.0f / M_PI);
    } else if (command.equalsIgnoreCase("trim+")) {
      theta_trim = constrain(theta_trim + 0.1f * M_PI / 180.0f, -10.0f * M_PI / 180.0f, 10.0f * M_PI / 180.0f);
      Serial0.printf("[CONTROL] trim=%+.2f deg\n", theta_trim * 180.0f / M_PI);
    } else if (command.equalsIgnoreCase("trim-")) {
      theta_trim = constrain(theta_trim - 0.1f * M_PI / 180.0f, -10.0f * M_PI / 180.0f, 10.0f * M_PI / 180.0f);
      Serial0.printf("[CONTROL] trim=%+.2f deg\n", theta_trim * 180.0f / M_PI);
    } else if (sscanf(command.c_str(), "yaw %f", &value) == 1) {
      dpsi_d = constrain(value, -YAW_MAX, YAW_MAX);
      Serial0.printf("[CONTROL] yaw rate=%.3f rad/s\n", dpsi_d);
    } else {
      Serial0.println("[ERROR] Unknown command; enter help to list commands");
    }
  }
}

void updateSerialControl() {
  while (Serial0.available()) {
    const char ch = static_cast<char>(Serial0.read());
    if (ch == '\r' || ch == '\n') {
      Serial0.println();
      handleSerialControlCommand(serial_command);
      serial_command = "";
    } else if (ch == '\b' || ch == 0x7F) {
      if (!serial_command.isEmpty()) {
        serial_command.remove(serial_command.length() - 1);
        Serial0.print("\b \b");
      }
    } else if (isPrintable(ch)) {
      serial_command += ch;
      Serial0.write(ch);
    }
  }
}

#if USE_WIFI_CONTROL
String urlDecode(String text) {
  text.replace('+', ' ');
  String decoded;
  decoded.reserve(text.length());
  for (size_t i = 0; i < text.length(); ++i) {
    if (text[i] == '%' && i + 2 < text.length() &&
        isxdigit(text[i + 1]) && isxdigit(text[i + 2])) {
      char hex[] = {text[i + 1], text[i + 2], '\0'};
      decoded += static_cast<char>(strtoul(hex, nullptr, 16));
      i += 2;
    } else {
      decoded += text[i];
    }
  }
  return decoded;
}

void sendControlHttpResponse(WiFiClient& client, const char* status,
                             const String& body) {
  client.printf("HTTP/1.1 %s\r\n", status);
  client.println("Content-Type: text/plain; charset=utf-8");
  client.println("Connection: close");
  client.println();
  client.print(body);
}

void sendHtmlResponse(WiFiClient& client, const char* html) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html; charset=utf-8");
  client.println("Cache-Control: no-store");   // always serve the current page
  client.println("Connection: close");
  client.println();
  client.print(html);
}

void sendJsonResponse(WiFiClient& client, const String& body) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: application/json");
  client.println("Cache-Control: no-store");
  client.println("Connection: close");
  client.println();
  client.print(body);
}

String buildStatusJson() {
  const float acc_norm = z.segment<3>(0).norm();
  const bool rw_saturated = fabsf(u(0)) >= MAX_TORQUE - 0.001f;
  const bool lw_saturated = fabsf(u(1)) >= MAX_TORQUE - 0.001f;
  String body;
  body.reserve(640);
  body += "{";
  body += "\"millis\":" + String(millis());
  body += ",\"mode\":\"" + String(serial_run_enabled ? "RUN" :
                                  (compute_only_enabled ? "COMPUTE_ONLY" : "STOP")) + "\"";
  body += ",\"run\":" + String(serial_run_enabled ? "true" : "false");
  body += ",\"compute_only\":" + String(compute_only_enabled ? "true" : "false");
  body += ",\"io\":{";
  body += "\"imu\":" + String(imu_read_ok ? "true" : "false");
  body += ",\"rw\":" + String(motor_rw_read_ok ? "true" : "false");
  body += ",\"lw\":" + String(motor_lw_read_ok ? "true" : "false") + "}";
  body += ",\"target\":{";
  body += "\"theta\":" + String(x_d(0), 6);
  body += ",\"v\":" + String(v_d, 6);
  body += ",\"yaw\":" + String(dpsi_d, 6);
  body += ",\"h\":" + String(h_d, 6) + "}";
  body += ",\"ekf\":{";
  body += "\"theta\":" + String(x(0), 6);
  body += ",\"theta_deg\":" + String(x(0) * 180.0f / M_PI, 3);
  body += ",\"theta_dot\":" + String(x(1), 6);
  body += ",\"v\":" + String(x(2), 6);
  body += ",\"yaw\":" + String(x(3), 6) + "}";
  body += ",\"imu\":{";
  body += "\"acc_x\":" + String(z(0), 6);
  body += ",\"acc_y\":" + String(z(1), 6);
  body += ",\"acc_z\":" + String(z(2), 6);
  body += ",\"acc_norm\":" + String(acc_norm, 6);
  body += ",\"gyro_x\":" + String(z(3), 6);
  body += ",\"gyro_y\":" + String(z(4), 6);
  body += ",\"gyro_z\":" + String(z(5), 6) + "}";
  body += ",\"wheel\":{";
  body += "\"rw\":" + String(z(6), 6);
  body += ",\"lw\":" + String(z(7), 6) + "}";
  body += ",\"current\":{";
  body += "\"rw\":" + String(iq_vec(0), 6);
  body += ",\"lw\":" + String(iq_vec(1), 6) + "}";
  body += ",\"torque\":{";
  body += "\"rw\":" + String(u(0), 6);
  body += ",\"lw\":" + String(u(1), 6);
  body += ",\"rw_saturated\":" + String(rw_saturated ? "true" : "false");
  body += ",\"lw_saturated\":" + String(lw_saturated ? "true" : "false") + "}";
  body += "}";
  return body;
}

const char DASHBOARD_HTML[] PROGMEM = R"HTML(
<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>WBR Control</title><style>
body{margin:0;background:#101318;color:#e7edf6;font-family:Arial,sans-serif}main{max-width:980px;margin:auto;padding:16px}h1{font-size:24px}.top{display:flex;gap:10px;flex-wrap:wrap;align-items:center}.pill{padding:8px 12px;border-radius:99px;background:#252d3a}.run{background:#164b2f}.stop{background:#552222}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;margin-top:12px}.card{background:#181e28;border:1px solid #2b3443;border-radius:12px;padding:12px}.label{color:#93a4ba;font-size:13px}.value{font-size:24px;margin-top:6px}.unit{font-size:13px;color:#93a4ba}.controls{display:grid;grid-template-columns:repeat(auto-fit,minmax(210px,1fr));gap:10px;margin:14px 0}.panel{background:#181e28;border:1px solid #2b3443;border-radius:12px;padding:12px}button{border:0;border-radius:10px;padding:10px 12px;margin:4px;background:#2d6cdf;color:white;font-weight:700}button.danger{background:#b83939}input{width:88px;background:#0f141c;color:#e7edf6;border:1px solid #3b4657;border-radius:8px;padding:8px}pre{white-space:pre-wrap;background:#0b0f15;border-radius:12px;padding:12px;color:#a7f3d0}.bad{color:#ff9b9b}.ok{color:#9bffbd}</style></head>
<body><main><h1>WBR Control Dashboard</h1><div class="top"><span id="mode" class="pill">mode</span><span id="age" class="pill">-- ms</span><span id="io" class="pill">io</span></div>
<section class="controls"><div class="panel"><button onclick="cmd('run')">RUN</button><button class="danger" onclick="cmd('stop')">STOP</button><button onclick="cmd('control on')">COMPUTE ONLY</button><button onclick="cmd('reset')">RESET</button></div><div class="panel">h <input id="h" type="number" step="0.005" value="0.0866"><button onclick="cmd('h '+h.value)">set</button><br>v <input id="v" type="number" step="0.1" value="0"><button onclick="cmd('v '+v.value)">set</button><br>yaw <input id="yaw" type="number" step="0.1" value="0"><button onclick="cmd('yaw '+yaw.value)">set</button></div><div class="panel"><b>Trim / Gain</b><br>trim <input id="trim" type="number" step="0.1" value="0"><button onclick="cmd('trim '+trim.value)">set</button><button onclick="cmd('trim+')">+0.1</button><button onclick="cmd('trim-')">-0.1</button><br>vgain <input id="vgain" type="number" step="0.5" value="1"><button onclick="cmd('vgain '+vgain.value)">set</button></div><div class="panel"><b>Keyboard</b><br>W/S forward/back, A/D turn<br>Space stop, Esc zero v/yaw<br>speed <input id="keyv" type="number" step="0.1" value="0.2"><br>yaw <input id="keyyaw" type="number" step="0.1" value="0.5"><div id="keys" class="pill">idle</div></div></section>
<section class="grid" id="cards"></section><pre id="raw">loading...</pre></main><script>
const fields=[['target.h','h','m'],['target.theta','target theta','rad'],['target.v','target v','m/s'],['target.yaw','target yaw','rad/s'],['ekf.theta_deg','theta','deg'],['ekf.theta_dot','theta dot','rad/s'],['ekf.v','v','m/s'],['ekf.yaw','yaw','rad/s'],['wheel.rw','wheel rw','rad/s'],['wheel.lw','wheel lw','rad/s'],['current.rw','current rw','A'],['current.lw','current lw','A'],['torque.rw','torque rw','Nm'],['torque.lw','torque lw','Nm'],['imu.acc_norm','acc norm','m/s2']];
const get=(o,p)=>p.split('.').reduce((a,k)=>a&&a[k],o),fmt=v=>typeof v==='number'?v.toFixed(3):v,ok=v=>'<span class="'+(v?'ok':'bad')+'">'+(v?'OK':'FAIL')+'</span>';
window.cmd=c=>fetch('/cmd?c='+encodeURIComponent(c)).then(update);window.update=()=>fetch('/api/status',{cache:'no-store'}).then(r=>r.json()).then(d=>{mode.textContent=d.mode;mode.className='pill '+(d.run?'run':'stop');age.textContent=d.millis+' ms';io.innerHTML='IMU '+ok(d.io.imu)+' RW '+ok(d.io.rw)+' LW '+ok(d.io.lw);cards.innerHTML=fields.map(f=>'<div class="card"><div class="label">'+f[1]+'</div><div class="value">'+fmt(get(d,f[0]))+'</div><div class="unit">'+f[2]+'</div></div>').join('');raw.textContent=JSON.stringify(d,null,2)}).catch(e=>{raw.textContent='offline: '+e});
const down={w:0,a:0,s:0,d:0};let lastV=0,lastYaw=0;const num=(id,def)=>{let v=parseFloat(document.getElementById(id).value);return isNaN(v)?def:v};
const drive=()=>{let vv=(down.w-down.s)*Math.abs(num('keyv',0.2)),yy=(down.d-down.a)*Math.abs(num('keyyaw',0.5));keys.textContent='W'+down.w+' A'+down.a+' S'+down.s+' D'+down.d+' | v '+vv.toFixed(2)+' yaw '+yy.toFixed(2);if(vv!==lastV){lastV=vv;fetch('/cmd?c='+encodeURIComponent('v '+vv))}if(yy!==lastYaw){lastYaw=yy;fetch('/cmd?c='+encodeURIComponent('yaw '+yy))}};
addEventListener('keydown',e=>{if(['INPUT','TEXTAREA'].includes(document.activeElement.tagName))return;let k=e.key.toLowerCase();if(k===' '){e.preventDefault();cmd('stop');return}if(k==='escape'){down.w=down.a=down.s=down.d=0;drive();return}if(k in down&&!e.repeat){e.preventDefault();down[k]=1;drive()}});
addEventListener('keyup',e=>{let k=e.key.toLowerCase();if(k in down){e.preventDefault();down[k]=0;drive()}});addEventListener('blur',()=>{down.w=down.a=down.s=down.d=0;drive()});setInterval(update,200);update();
</script></body></html>
)HTML";

void beginWiFiControl() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial0.print("[WIFI] Connecting to ");
  Serial0.println(ssid);
  const uint32_t start_ms = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start_ms < 10000) {
    delay(250);
    Serial0.print('.');
  }
  Serial0.println();
  if (WiFi.status() == WL_CONNECTED) {
    control_server.begin();
    control_server_started = true;
    Serial0.print("[WIFI] Control server: http://");
    Serial0.println(WiFi.localIP());
  } else {
    Serial0.println("[WIFI] Connect failed; will retry in loop");
  }
}

void updateWiFiControl() {
  static uint32_t last_wifi_retry_ms = 0;
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - last_wifi_retry_ms >= 10000) {
      last_wifi_retry_ms = millis();
      Serial0.println("[WIFI] Reconnecting...");
      WiFi.disconnect();
      WiFi.begin(ssid, password);
    }
    return;
  }

  if (!control_server_started) {
    control_server.begin();
    control_server_started = true;
    Serial0.print("[WIFI] Control server: http://");
    Serial0.println(WiFi.localIP());
  }

  WiFiClient client = control_server.accept();
  if (!client) return;

  client.setTimeout(50);
  String request = client.readStringUntil('\r');
  while (client.available()) client.read();

  const int first_space = request.indexOf(' ');
  const int second_space = request.indexOf(' ', first_space + 1);
  if (first_space < 0 || second_space < 0) {
    sendControlHttpResponse(client, "400 Bad Request", "bad request\n");
    client.stop();
    return;
  }

  String path = request.substring(first_space + 1, second_space);
  String command;
  if (path == "/") {
    sendHtmlResponse(client, DASHBOARD_HTML);
    client.stop();
    return;
  } else if (path == "/api/status") {
    sendJsonResponse(client, buildStatusJson());
    client.stop();
    return;
  } else if (path == "/status") {
    command = "status";
  } else if (path.startsWith("/cmd?c=")) {
    command = urlDecode(path.substring(7));
  } else if (path.startsWith("/cmd/")) {
    command = urlDecode(path.substring(5));
    command.replace('/', ' ');
  } else {
    sendControlHttpResponse(client, "404 Not Found",
                            "use /cmd?c=run, /cmd?c=stop, /cmd?c=h%200.12, /cmd?c=v%200.2, /cmd?c=yaw%200.1, /status\n");
    client.stop();
    return;
  }

  handleSerialControlCommand(command);
  String body = "ok cmd=" + command + "\n";
  body += "run=" + String(serial_run_enabled ? "ON" : "OFF") +
          " compute_only=" + String(compute_only_enabled ? "ON" : "OFF") +
          " h=" + String(h_d, 3) + " v=" + String(v_d, 3) +
          " yaw=" + String(dpsi_d, 3) + "\n";
  sendControlHttpResponse(client, "200 OK", body);
  client.stop();
}
#else
void updateWiFiControl() {}
#endif

void printDiagnosticSnapshot(bool refresh_measurements) {
  if (refresh_measurements) {
    imu_read_ok = MPU6050.readData();
    if (imu_read_ok) MPU6050.getIMUMeasurement(z);
    motor_rw_read_ok = ServoRW.sendCommandReadMotorState2();
    motor_lw_read_ok = ServoLW.sendCommandReadMotorState2();
    VYB_controller.getMotorSpeedMeasurement(z);
    VYB_controller.getMotorCurrentMeasurement(iq_vec);
  }

  const float acc_norm = z.segment<3>(0).norm();
  const bool rw_saturated = fabsf(u(0)) >= MAX_TORQUE - 0.001f;
  const bool lw_saturated = fabsf(u(1)) >= MAX_TORQUE - 0.001f;
  Serial0.printf("DIAG io imu=%s rw=%s lw=%s\n",
                 imu_read_ok ? "OK" : "FAIL",
                 motor_rw_read_ok ? "OK" : "FAIL",
                 motor_lw_read_ok ? "OK" : "FAIL");
  Serial0.printf("DIAG acc[m/s2] x=%+.3f y=%+.3f z=%+.3f norm=%.3f\n",
                 z(0), z(1), z(2), acc_norm);
  Serial0.printf("DIAG gyro[rad/s] x=%+.4f y=%+.4f z=%+.4f\n",
                 z(3), z(4), z(5));
  Serial0.printf("DIAG wheel[rad/s] rw=%+.3f lw=%+.3f current[A] rw=%+.3f lw=%+.3f\n",
                 z(6), z(7), iq_vec(0), iq_vec(1));
  Serial0.printf("DIAG ekf theta=%+.4f theta_dot=%+.4f v=%+.3f yaw=%+.3f\n",
                 x(0), x(1), x(2), x(3));
  Serial0.printf("DIAG target theta=%+.4f v=%+.3f yaw=%+.3f\n",
                 x_d(0), x_d(2), x_d(3));
  Serial0.printf("DIAG torque[Nm] rw=%+.4f%s lw=%+.4f%s mode=%s\n",
                 u(0), rw_saturated ? " SAT" : "",
                 u(1), lw_saturated ? " SAT" : "",
                 serial_run_enabled ? "RUN" :
                 (compute_only_enabled ? "COMPUTE_ONLY" : "STOP"));
}

// ==============================================================================
//                                    SETUP
// ==============================================================================
void setup() {
  // 串行通信、接收器、HR控制器初始化
  Serial0.begin(SERIAL_BAUDRATE, SERIAL_8N1, DEBUG_SERIAL_RX_PIN, DEBUG_SERIAL_TX_PIN);
  if (USE_SBUS_RECEIVER) receiver.begin();
  if (!HR_controller.begin()) {
    Serial.println("[ERROR] Failed to initialize LU9685 I2C bus");
  }
  // Power-up pose: drive the hip servos to their centre (theta_hips = 0)
  // so the legs sit in a known position. Nothing else moves them until RUN.
  delay(300);  // let the LU9685 finish powering up before the first write
  HR_controller.controlHipServos(Eigen::Vector2f::Zero());

  // IMU（MPU6050）初始化
  if (!MPU6050.begin()) {
    Serial.println("[ERROR] Fail to initialize IMU.");
  }

  motor1Serial.begin(MOTOR_BAUDRATE, SERIAL_8N1, MOTOR1_RX_PIN, MOTOR1_TX_PIN);
  motor2Serial.begin(MOTOR_BAUDRATE, SERIAL_8N1, MOTOR2_RX_PIN, MOTOR2_TX_PIN);

#if USE_WIFI_CONTROL
  beginWiFiControl();
#endif

  // WIFI连接
  if (USE_WIFI_LOGGER) WIFI_Logger.begin();

  // 检查PSRAM状态并初始化
  if (psramFound()) {
    Serial.println("PSRAM available.");
    if (!psramInit()) {
      Serial.println("PSRAM initialization failed!");
      while (1) {}  // 初始化失败时无限循环
    } else {
      Serial.println("PSRAM initialized successfully!");
    }
    Serial.printf("PSRAM size: %d bytes\n", ESP.getPsramSize());  // PSRAM 大小输出
  } else {
    Serial.println("PSRAM not available.");
    while (1) {}  // 未检测到 PSRAM 时无限循环
  }

  //等待接收SBUS数据（超时处理）
  Timer receiver_timer(Timer::TimerType::Millis);
  receiver_timer.start();
  const unsigned long timeout = 5000;  // 将超时设置为 5 秒

  while (USE_SBUS_RECEIVER && !receiver.readData()) {
    if (receiver_timer.getDuration() > timeout) {
      Serial.println("Timeout: No data received from SBUS.");
      receiver_timer.start();  // 重置超时
    }
  }
  if (USE_SBUS_RECEIVER) receiver.updateData();

  // Logger pre-allocation ==============================================
#if USE_WIFI_LOGGER
  WIFI_Logger.readyToLogValue("cal_time");

  WIFI_Logger.readyToLogTimeStamp();  // 时间记录
  // Desired states
  WIFI_Logger.readyToLogValue("h_d"); 
  WIFI_Logger.readyToLogValue("theta_d");
  WIFI_Logger.readyToLogValue("v_d");
  WIFI_Logger.readyToLogValue("psi_dot_d");
  
  // Estimated states
  WIFI_Logger.readyToLogValue("theta_hat");
  WIFI_Logger.readyToLogValue("theta_dot_hat");  // 时间记录
  WIFI_Logger.readyToLogValue("v_hat");          // 时间记录
  WIFI_Logger.readyToLogValue("psi_dot_hat");    // 时间记录

  // Control inputs
  WIFI_Logger.readyToLogValue("tau_RW");  // 时间记录
  WIFI_Logger.readyToLogValue("tau_LW");  // 时间记录

  // Measurements
  WIFI_Logger.readyToLogValue("acc_x");
  WIFI_Logger.readyToLogValue("acc_y");  // 时间记录
  WIFI_Logger.readyToLogValue("acc_z");  // 时间记录
  WIFI_Logger.readyToLogValue("gyr_x");  // 时间记录
  WIFI_Logger.readyToLogValue("gyr_y");
  WIFI_Logger.readyToLogValue("gyr_z");         // 时间记录
  WIFI_Logger.readyToLogValue("theta_dot_RW");  // 时间记录
  WIFI_Logger.readyToLogValue("theta_dot_LW");  // 时间记录

  WIFI_Logger.readyToLogValue("current_RW");
  WIFI_Logger.readyToLogValue("current_LW");
#endif
  // =======================================================================

  //开始测量时间
  log_timer.start();
  sampling_timer.start();
}

// ==============================================================================
//                                    LOOP
// ==============================================================================
void loop() {
  updateSerialControl();
  updateWiFiControl();

  if (diagnostic_output_enabled && millis() - last_diagnostic_ms >= 1000) {
    last_diagnostic_ms = millis();
    printDiagnosticSnapshot(!serial_run_enabled && !compute_only_enabled);
  }

  // 仅当采样时间结束时执行
  if (sampling_timer.getDuration() >= dt * 1000) {
    // 经过时间输出
    Serial.print("SamplingTime(ms):");
    Serial.print(sampling_timer.getDuration());
    Serial.print(" ");

    sampling_timer.start();  // 初始化采样定时器


    if (USE_SBUS_RECEIVER && receiver.readData()) {
      receiver.updateData();
    }

    if (serial_run_enabled || compute_only_enabled ||
        (USE_SBUS_RECEIVER && receiver.isRun())) {
      // Running Mode
      //// update Pol state and input for EKF ////
      Pol.setState(x);
      // Pol.setInput(u);
      Pol.setInput(u_prev);  // u_k-2

      // measurement update
      imu_read_ok = MPU6050.readData();  // read k-th IMU measurements
      if (imu_read_ok) MPU6050.getIMUMeasurement(z);

      motor_rw_read_ok = ServoRW.sendCommandReadMotorState2();
      motor_lw_read_ok = ServoLW.sendCommandReadMotorState2();
      VYB_controller.getMotorSpeedMeasurement(z);
      VYB_controller.getMotorCurrentMeasurement(iq_vec);

      //// state estimation ////
      if (!Estimator.estimate_state(x, z)) {
        // Diverge Safe Gaurd
        ServoLW.sendTorqueControlCommand(0);
        ServoRW.sendTorqueControlCommand(0);
        while (true) {
          Serial.println("Mass matrix Singularity Error. Change mode to Off Mode...");
          x.setZero();
          u.setZero();
          Estimator.reset_estimator();
          if (USE_SBUS_RECEIVER && receiver.readData()) {
            receiver.updateData();
          }
          delay(500);
          if (!serial_run_enabled &&
              (!USE_SBUS_RECEIVER || !receiver.isRun())) {
            return;
          }
        }
      }

      //// Get Desired States from receiver ////
      if (USE_SBUS_RECEIVER) {
        receiver.updateDesiredStates();
        h_d = receiver.getDesiredHeight();
        v_d = receiver.getDesiredVel();
        dpsi_d = receiver.getDesiredYawVel();
      }
      phi_d = 0;  // roll control disable

      x_d.segment<2>(2) << v_d, dpsi_d;

      //// calculate CoM and Inertia from CoM Calculator ////
      Pol.setHR(h_d, phi_d);
      Pol.calculate_com_and_inertia();  // 这里theta_hips也是用逆运动学计算的。
      Pol.get_theta_eq(x_d(0));         // update desired pitch angle with equilibrium point
      x_d(0) += theta_trim;             // operator trim offset

      //// compute VYB controller gain ////
      VYB_controller.computeGainK(h_d);
      VYB_controller.computeInput(x_d, x);

      //// Send control command of HR controller and VYB controller
      if (serial_run_enabled || (USE_SBUS_RECEIVER && receiver.isRun())) {
        HR_controller.controlHipServos(Pol.get_theta_hips());
        VYB_controller.sendControlCommand();
      }
      u_prev = u;
      u = VYB_controller.getInputVector();

      //============= Logging ======================================================================
#if USE_WIFI_LOGGER
      // Logging calculating time and timestamp
      WIFI_Logger.logValue("cal_time", sampling_timer.getDuration());  // Log the calculating time
      WIFI_Logger.logTimeStamp(log_timer.getDuration());               // Log the current timestamp

      // Desired states (reference values for control)
      WIFI_Logger.logValue("h_d", h_d);           // Desired height
      WIFI_Logger.logValue("theta_d", x_d(0));    // Desired pitch angle (theta)
      WIFI_Logger.logValue("v_d", x_d(2));        // Desired velocity
      WIFI_Logger.logValue("psi_dot_d", x_d(3));  // Desired yaw rate (psi_dot)
      

      // Estimated states (current system state estimates)
      WIFI_Logger.logValue("theta_hat", x(0));      // Estimated pitch angle (theta)
      WIFI_Logger.logValue("theta_dot_hat", x(1));  // Estimated pitch rate (theta_dot)
      WIFI_Logger.logValue("v_hat", x(2));          // Estimated velocity
      WIFI_Logger.logValue("psi_dot_hat", x(3));    // Estimated yaw rate (psi_dot)

      // Control inputs (commands to the system)
      WIFI_Logger.logValue("tau_RW", u(0));  // Control torque for the right wheel (RW)
      WIFI_Logger.logValue("tau_LW", u(1));  // Control torque for the left wheel (LW)

      // Measurements (sensor readings)
      WIFI_Logger.logValue("acc_x", z(0));         // Acceleration in x-direction
      WIFI_Logger.logValue("acc_y", z(1));         // Acceleration in y-direction
      WIFI_Logger.logValue("acc_z", z(2));         // Acceleration in z-direction
      WIFI_Logger.logValue("gyr_x", z(3));         // Gyroscope reading in x-direction
      WIFI_Logger.logValue("gyr_y", z(4));         // Gyroscope reading in y-direction
      WIFI_Logger.logValue("gyr_z", z(5));         // Gyroscope reading in z-direction
      WIFI_Logger.logValue("theta_dot_RW", z(6));  // Angular velocity of the right wheel
      WIFI_Logger.logValue("theta_dot_LW", z(7));  // Angular velocity of the left wheel

      // Current measurements for the wheels
      WIFI_Logger.logValue("current_RW", iq_vec(0));  // Current for the right wheel
      WIFI_Logger.logValue("current_LW", iq_vec(1));  // Current for the left wheel
#endif
      //=============================================================================================
    } else if (serial_reset_requested ||
               (USE_SBUS_RECEIVER && receiver.isReset())) {
      // Estimator Reset
      x_d.setZero();
      VYB_controller.theta_d = 0.f;
      x.setZero();
      u.setZero();
      Estimator.reset_estimator();
      if (USE_WIFI_LOGGER) WIFI_Logger.resetLogData();
      log_timer.start();
      serial_reset_requested = false;

    } else {
      // Off Mode
      ServoLW.sendTorqueControlCommand(0);
      ServoRW.sendTorqueControlCommand(0);
      u.setZero();

      if (USE_WIFI_LOGGER) WIFI_Logger.handleClientRequests();

      Pol.setHR(h_d, phi_d);
      Pol.calculate_com_and_inertia();
      Pol.get_theta_eq(x_d(0));
      x_d(0) += theta_trim;

      Pol.setState(x);
      Pol.setInput(u);

      // measurement update
      MPU6050.readData();
      MPU6050.getIMUMeasurement(z);
      VYB_controller.getMotorSpeedMeasurement(z);
      // state estimation
      if (!Estimator.estimate_state(x, z)) {
        // Diverge Safe Gaurd
        ServoLW.sendTorqueControlCommand(0);
        ServoRW.sendTorqueControlCommand(0);
        while (true) {
          Serial.println("Mass matrix Singularity Error. Change mode to Off Mode...");
          x.setZero();
          u.setZero();
          Estimator.reset_estimator();
          if (USE_SBUS_RECEIVER && receiver.readData()) {
            receiver.updateData();
          }
          delay(500);
          if (!serial_run_enabled &&
              (!USE_SBUS_RECEIVER || !receiver.isRun())) {
            return;
          }
        }
      }

      // //============= Logging ======================================================================
      // // Logging calculating time and timestamp
      // WIFI_Logger.logValue("cal_time", sampling_timer.getDuration());  // Log the calculating time
      // WIFI_Logger.logTimeStamp(log_timer.getDuration());               // Log the current timestamp

      // // Desired states (reference values for control)
      // WIFI_Logger.logValue("h_d", h_d);           // Desired height
      // WIFI_Logger.logValue("theta_d", x_d(0));    // Desired pitch angle (theta)
      // WIFI_Logger.logValue("v_d", x_d(2));        // Desired velocity
      // WIFI_Logger.logValue("psi_dot_d", x_d(3));  // Desired yaw rate (psi_dot)

      // // Estimated states (current system state estimates)
      // WIFI_Logger.logValue("theta_hat", x(0));      // Estimated pitch angle (theta)
      // WIFI_Logger.logValue("theta_dot_hat", x(1));  // Estimated pitch rate (theta_dot)
      // WIFI_Logger.logValue("v_hat", x(2));          // Estimated velocity
      // WIFI_Logger.logValue("psi_dot_hat", x(3));    // Estimated yaw rate (psi_dot)

      // // Control inputs (commands to the system)
      // WIFI_Logger.logValue("tau_RW", u(0));  // Control torque for the right wheel (RW)
      // WIFI_Logger.logValue("tau_LW", u(1));  // Control torque for the left wheel (LW)

      // // Measurements (sensor readings)
      // WIFI_Logger.logValue("acc_x", z(0));         // Acceleration in x-direction
      // WIFI_Logger.logValue("acc_y", z(1));         // Acceleration in y-direction
      // WIFI_Logger.logValue("acc_z", z(2));         // Acceleration in z-direction
      // WIFI_Logger.logValue("gyr_x", z(3));         // Gyroscope reading in x-direction
      // WIFI_Logger.logValue("gyr_y", z(4));         // Gyroscope reading in y-direction
      // WIFI_Logger.logValue("gyr_z", z(5));         // Gyroscope reading in z-direction
      // WIFI_Logger.logValue("theta_dot_RW", z(6));  // Angular velocity of the right wheel
      // WIFI_Logger.logValue("theta_dot_LW", z(7));  // Angular velocity of the left wheel

      // // Current measurements for the wheels
      // WIFI_Logger.logValue("current_RW", iq_vec(0));  // Current for the right wheel
      // WIFI_Logger.logValue("current_LW", iq_vec(1));  // Current for the left wheel
      // //=============================================================================================

      serialPrintStates();
      // MPU6050.printData();
      Serial.println(" Off Mode");
    }
  }
}

void serialPrintStates() {
  Serial.print("theta:");
  Serial.print(x(0) * 180 / M_PI, 6);
  Serial.print(" ");
  Serial.print("theta_dot:");
  Serial.print(x(1) * 180 / M_PI, 6);
  Serial.print(" ");
  Serial.print("v:");
  Serial.print(x(2), 6);
  Serial.print(" ");
  Serial.print("psi_dot:");
  Serial.print(x(3) * 180 / M_PI, 6);
  Serial.print(" ");
  Serial.print("u_RW:");
  Serial.print(u(0), 6);
  Serial.print(" ");
  Serial.print("u_LW:");
  Serial.print(u(1), 6);
  Serial.print(" ");
}

#endif  // standalone test selection
