#include <WiFi.h>
#include <WebSocketsClient.h>
#include <SPI.h>
#include <ArduinoJson.h>
#include <PID_v1.h>
#include <Fuzzy.h>
#if __has_include("esp_eap_client.h")
  #include "esp_eap_client.h"
#else
  #include "esp_wpa2.h"
#endif

#define LDR 36
#define LED 2

Fuzzy *fuzzy = new Fuzzy();
float pwm_fuzzy = 0; //PWM atual calculado pelo Fuzzy

// ======= VARIÁVEIS DOS FILTROS DIGITAIS DO LDR =======
int filter_type = 1; // 1 = IIR Exponencial (EMA), 2 = Média Móvel (FIR)
float leitura_filtrada = 0;
double ldr_max = 0;
double ldr_min = 0;

// Filtro 1: IIR Exponencial
const float alpha_iir = 0.35;

// Filtro 2: Média Móvel Circular (16 amostras)
const int NUM_AMOSTRAS_MM = 16;
float buffer_mm[NUM_AMOSTRAS_MM] = {0};
int idx_mm = 0;


// ======= CONFIGURAÇÕES DE REDE =======
// Opção 1: Rede Residencial / Padrão 
const char *ssid_1 = "Rede_wifi";
const char *password_1 = "Senha";

// Opção 2: Rede Institucional eduroam 
const char *ssid_eduroam = "ufop";
#define EAP_IDENTITY "ID"
#define EAP_USERNAME "ID"
#define EAP_PASSWORD "Senha"


#define CONECTAR_NA_NUVEM true

#if CONECTAR_NA_NUVEM
  const char *websocket_server_host = "projetoteoria3.onrender.com"; 
  const uint16_t websocket_server_port = 443;
#else
  const char *websocket_server_host = "192.168.1.213"; 
  const uint16_t websocket_server_port = 3000;
#endif

const char *websocket_path = "/";

// ======= CONFIGURAÇÕES DO PID =======
double kp = 0.2; 
double ki = 0.67; 
double kd = 0.0;

float Kx = 0.2;  // Ação imediata (mola) contra a perturbação
float Ki = 0.67;  // Tração (motor) para regressar ao SetPoint

double SetPoint = 0;
double u_real = 0;
double Input = 0;

PID myPID(&Input, &u_real, &SetPoint, kp, ki, kd, REVERSE);

unsigned long lastSendTime = 0;
const unsigned long sendInterval = 100; // Taxa de 100ms (10Hz) para coincidir com Ts = 0.1s do modelo ARX // Gráfico atualiza a cada 200ms

WebSocketsClient webSocket;
int control_type = 0;

// ======= VARIÁVEIS DE MALHA ABERTA (MANUAL PWM) =======
float pwm_manual = 0.0;
bool has_manual_pwm = false;

bool power = false;
double setpoint_info = 0;

void ConnectWifi() {
  WiFi.disconnect(true);
  delay(200);
  WiFi.mode(WIFI_STA);

  int ciclo = 1;
  while (WiFi.status() != WL_CONNECTED) {
    // -------------------------------------------------------------
    // TENTATIVA 1: Rede Principal 
    // -------------------------------------------------------------
    Serial.printf("\n[Wi-Fi - Ciclo %d] Tentando Opcao 1: '%s'...", ciclo, ssid_1);
    WiFi.begin(ssid_1, password_1);

    int tentativas = 0;
    while (WiFi.status() != WL_CONNECTED && tentativas < 20) { // Aguarda ~10 segundos
      delay(500);
      Serial.print(".");
      tentativas++;
    }

    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("\n✓ Conectado com sucesso a Rede 1 (%s)!\n", ssid_1);
      Serial.printf("  IP local: %s | RSSI: %d dBm\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
      return;
    }

    // -------------------------------------------------------------
    // TENTATIVA 2: Rede Institucional eduroam 
    // -------------------------------------------------------------
    Serial.printf("\n[Wi-Fi] Falha ao conectar em '%s'. Alternando para Opcao 2 ('%s' - WPA2 Enterprise)...\n", ssid_1, ssid_eduroam);
    WiFi.disconnect(true);
    delay(400);
    WiFi.mode(WIFI_STA);

    // Configura credenciais 802.1x (PEAP/MSCHAPv2)
    #if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
      esp_eap_client_set_identity((uint8_t *)EAP_IDENTITY, strlen(EAP_IDENTITY));
      esp_eap_client_set_username((uint8_t *)EAP_USERNAME, strlen(EAP_USERNAME));
      esp_eap_client_set_password((uint8_t *)EAP_PASSWORD, strlen(EAP_PASSWORD));
      esp_wifi_sta_enterprise_enable();
    #else
      esp_wifi_sta_wpa2_ent_set_identity((uint8_t *)EAP_IDENTITY, strlen(EAP_IDENTITY));
      esp_wifi_sta_wpa2_ent_set_username((uint8_t *)EAP_USERNAME, strlen(EAP_USERNAME));
      esp_wifi_sta_wpa2_ent_set_password((uint8_t *)EAP_PASSWORD, strlen(EAP_PASSWORD));
      esp_wifi_sta_wpa2_ent_enable();
    #endif

    WiFi.begin(ssid_eduroam);

    tentativas = 0;
    while (WiFi.status() != WL_CONNECTED && tentativas < 28) { 
      delay(500);
      Serial.print(".");
      tentativas++;
    }

    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("\n✓ Conectado com sucesso ao eduroam!\n");
      Serial.printf("  IP local: %s | RSSI: %d dBm\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
      return;
    }

    Serial.println("\n[Wi-Fi] eduroam tambem nao respondeu. Reiniciando ciclo de busca em 2 segundos...");
    WiFi.disconnect(true);
    delay(2000);
    ciclo++;
  }
}

void webSocketEvent(WStype_t type, uint8_t *payload, size_t length) {
  switch (type) {
    case WStype_CONNECTED:
      Serial.println("[WebSocket] Conectado à Interface!");
      webSocket.sendTXT("{\"type\": \"esp\", \"ldr_min\": " + String((int)ldr_min) + ", \"ldr_max\": " + String((int)ldr_max) + "}");
      break;
    
    case WStype_DISCONNECTED:
      Serial.println("[WebSocket] Desconectado da Interface!");
      break;

    case WStype_TEXT:
      StaticJsonDocument<256> doc;
      if (deserializeJson(doc, payload) == DeserializationError::Ok) {
        
        // Trava de segurança: só altera se o dado realmente chegar
        if (doc.containsKey("filterMode")) {
          filter_type = (int)doc["filterMode"];
          Serial.printf("[WebSocket] Filtro selecionado: %d\n", filter_type);
        }
        if (doc.containsKey("controlMode")) {
          if (doc["controlMode"].is<int>()) {
            control_type = (int)doc["controlMode"];
          } else {
            String m = doc["controlMode"].as<String>();
            if (m == "OPEN_LOOP" || m == "MANUAL" || m == "0") control_type = 0;
            else if (m == "PID" || m == "1") control_type = 1;
            else if (m == "STATE_SPACE" || m == "2") control_type = 2;
            else if (m == "FUZZY" || m == "3") control_type = 3;
          }
          Serial.printf("[WebSocket] Modo de Controle alterado para: %d\n", control_type);
        }
        if (doc.containsKey("isRunning")) {
          power = doc["isRunning"];
        }
        if (doc.containsKey("pwm")) {
          pwm_manual = doc["pwm"].as<float>();
          has_manual_pwm = true;
          if (control_type == 0) {
            u_real = constrain(pwm_manual, 0, 255);
          }
        }
        if (doc.containsKey("setpoint")) {
          setpoint_info = doc["setpoint"].as<float>();
          float setpoint_data = setpoint_info / 100.0;
          SetPoint = ldr_min + (setpoint_data * (ldr_max - ldr_min));
          if (control_type == 0 && !has_manual_pwm) {
            u_real = constrain((setpoint_info / 100.0) * 255.0, 0, 255);
          }
        }
        if (doc.containsKey("kp")) {
          kp = (double)doc["kp"];
          ki = (double)doc["ki"];
          kd = (double)doc["kd"];
          myPID.SetTunings(kp, ki, kd);
          Serial.printf("Ganhos PID Atualizados: Kp=%.2f Ki=%.2f Kd=%.2f\n", kp, ki, kd);
        }
        if (doc.containsKey("kx")) {
          Kx = (float)doc["kx"];
          Ki = (float)doc["kiss"];
          Serial.printf("Ganhos Estados Atualizados: Kx=%.2f Ki=%.2f\n", Kx, Ki);
        }
        if (doc.containsKey("calibrate")) {
          Serial.println("[WebSocket] Comando de RECALIBRACAO recebido da Web!");
          calibracao();
          String ackCalib = "{\"ack\": true, \"type\": \"calibrado\", \"ldr_min\": " + String((int)ldr_min) + ", \"ldr_max\": " + String((int)ldr_max) + "}";
          webSocket.sendTXT(ackCalib);
        }
        if (doc.containsKey("type") && doc["type"] == "ping") {
          unsigned long t0 = doc["t0"];
          String pong = "{\"type\": \"pong\", \"t0\": " + String(t0) + "}";
          webSocket.sendTXT(pong);
        }

      }
      break;
  }
}


float calcularLuxPorResistencia(float adc) {
  if (ldr_min <= ldr_max + 50.0) {
    return 12.0; // Caso de contingência se não calibrado
  }
  
  // Normalização óptica dinâmica (0.0 no escuro até 1.0 no LED 100%)
  float norm = (float)(ldr_min - adc) / (float)(ldr_min - ldr_max);
  if (norm < 0.0) norm = 0.0;
  if (norm > 1.0) norm = 1.0;
  
  // Equação analítica contínua de iluminância
  float lux = 12.0 + 443.0 * pow(norm, 2.8724);
  return lux;
}

void enviarTemperatura(float leituraLDR, int leituraLED) {
  uint32_t freeHeap = ESP.getFreeHeap();
  int rssi = WiFi.RSSI();
  unsigned long uptimeSec = millis() / 1000;
  
  // Leitura da temperatura interna do ESP32 (sensor on-chip)
  float chipTemp = 0.0;
  #ifdef ESP32
  chipTemp = temperatureRead();
  #endif

  // Cálculo da iluminância física em Lux exclusivamente a partir da resistência do LDR
  float lux = calcularLuxPorResistencia(leituraLDR);

  String json = "{\"LeituraLDR\":" + String(leituraLDR, 1) + 
                ",\"Lux\":" + String(lux, 1) + 
                ",\"AtuadorLED\":" + String(leituraLED) + 
                ",\"ldr_min\":" + String((int)ldr_min) + 
                ",\"ldr_max\":" + String((int)ldr_max) + 
                ",\"heap\":" + String(freeHeap) + 
                ",\"rssi\":" + String(rssi) + 
                ",\"uptime\":" + String(uptimeSec) + 
                ",\"temp\":" + String(chipTemp, 1) + "}";
  webSocket.sendTXT(json);
}

void calibracao() {
  Serial.println("[Calibração] Medindo luz ambiente da sala (LED apagado)...");
  analogWrite(LED, 0);
  delay(600);

  // Média de 50 leituras com intervalo de 10ms (filtra ruído elétrico e oscilação de 60Hz das lâmpadas)
  long soma_min = 0;
  for (int i = 0; i < 50; i++) {
    soma_min += analogRead(LDR);
    delay(10);
  }
  ldr_min = soma_min / 50.0;

  Serial.println("[Calibração] Medindo pico óptico do LED (PWM = 255)...");
  analogWrite(LED, 255);
  delay(600);

  long soma_max = 0;
  for (int i = 0; i < 50; i++) {
    soma_max += analogRead(LDR);
    delay(10);
  }
  ldr_max = soma_max / 50.0;

  analogWrite(LED, 0);

  // Trava de seguranca: se o LED nao estiver conectado ou a variacao for insuficiente
  if (abs(ldr_max - ldr_min) < 120) {
    ldr_min = 500;
    ldr_max = 3500;
    Serial.println("Aviso: Variacao optica baixa. Usando limites nominais seguros (500 a 3500).");
  } else {
    Serial.printf("[Calibracao OK] Ambiente ldr_min=%.1f | LED Max ldr_max=%.1f\n", ldr_min, ldr_max);
  }

  // Recalcula o SetPoint com base nos novos limites ópticos
  float setpoint_data = setpoint_info / 100.0;
  SetPoint = ldr_min + (setpoint_data * (ldr_max - ldr_min));
}

void setup() {
  Serial.begin(115200);
  pinMode(LDR, INPUT);
  pinMode(LED, OUTPUT);
  
  // Calibração de Alta Fidelidade do ADC do ESP32:
  analogReadResolution(12); // Resolução máxima de 12 bits (0 a 4095)
  analogSetAttenuation(ADC_11db); // Atenuação de 11dB (Faixa de medição plena: 0V a ~3.1V)

  ConnectWifi();
  
  #if CONECTAR_NA_NUVEM
  // Conexao segura WSS com criptografia SSL/TLS (porta 443)
  Serial.println("[WebSocket] Conectando via WSS seguro (porta 443)...");
  webSocket.beginSSL(websocket_server_host, websocket_server_port, websocket_path);
#else
  Serial.println("[WebSocket] Conectando via WS local (porta 3000)...");
  webSocket.begin(websocket_server_host, websocket_server_port, websocket_path);
#endif
  webSocket.enableHeartbeat(15000, 3000, 2);
  webSocket.onEvent(webSocketEvent);
  webSocket.setReconnectInterval(2000);
  setupFuzzy();
  calibracao();

  // Inicializa todos os filtros com a luz real do ambiente para evitar degraus transitórios
  float leitura_inicial = analogRead(LDR);
  leitura_filtrada = leitura_inicial;
  Input = leitura_inicial;
  for (int i = 0; i < NUM_AMOSTRAS_MM; i++) {
    buffer_mm[i] = leitura_inicial;
  }

  myPID.SetMode(AUTOMATIC);
  myPID.SetOutputLimits(0, 255);
  myPID.SetSampleTime(20); // O PID calcula exatamente a cada 20ms
}

// Variáveis globais para o estado integrador e ganhos do Espaço de Estados
float estado_integral_ss = 0.0;
double u_ss = 0.0;


double calcularEspacoEstados(double leitura_ldr, double setpoint) {
  // 1. Trabalhar com o Estado de Desvio (Delta x)
  float delta_x = leitura_ldr - setpoint; 
  float erro = setpoint - leitura_ldr; 
  
  // 2. Ganhos K = [Kx  Ki]
  // Utiliza as variáveis globais Kx e Ki atualizáveis em tempo real via Web
  
  // 3. Trava Anti-Windup do Integrador
  bool saturado_max = (u_ss >= 255 && erro < 0);
  bool saturado_min = (u_ss <= 0 && erro > 0);
  
  if (!saturado_max && !saturado_min) {
     estado_integral_ss += (erro * 0.02); // Integra a 50Hz (20ms)
  }

  // 4. Lei de Controle LQI para Ação Reversa
  u_ss = (Kx * delta_x) - (Ki * estado_integral_ss);
  
  // Saturação do Atuador
  if (u_ss > 255) u_ss = 255;
  if (u_ss < 0) u_ss = 0;

  return u_ss;
}

void setupFuzzy() {
  // 1. ENTRADA: Erro Instantâneo (SetPoint - Leitura LDR)
  // Redimensionado para reagir com força a desvios menores do novo LDR
  FuzzyInput *erro = new FuzzyInput(1);

  // Parâmetros: FuzzySet(a, b, c, d)
  FuzzySet *erroNegGrande  = new FuzzySet(-4095, -4095, -500, -120); // Muito escuro (acelera logo!)
  FuzzySet *erroNegPequeno = new FuzzySet(-200, -80, -25, -10);      // Pouco escuro (ajuste fino)
  FuzzySet *erroZero       = new FuzzySet(-25, -10, 10, 25);         // Na meta (estável, sem tremer)
  FuzzySet *erroPosPequeno = new FuzzySet(10, 25, 80, 200);          // Pouco claro (ajuste fino)
  FuzzySet *erroPosGrande  = new FuzzySet(120, 500, 4095, 4095);     // Muito claro (corta forte!)

  erro->addFuzzySet(erroNegGrande);
  erro->addFuzzySet(erroNegPequeno);
  erro->addFuzzySet(erroZero);
  erro->addFuzzySet(erroPosPequeno);
  erro->addFuzzySet(erroPosGrande);
  fuzzy->addFuzzyInput(erro);

  // 2. SAÍDA: Delta PWM (Mais potente para eliminar a lentidão)
  FuzzyOutput *deltaPwm = new FuzzyOutput(1);

  // Salto de até 8.0 por ciclo no erro grande (antes era apenas 2.5)
  FuzzySet *aumentaMuito = new FuzzySet(3.0, 5.0, 8.0, 8.0);
  FuzzySet *aumentaPouco = new FuzzySet(0.4, 1.0, 1.5, 2.5);
  FuzzySet *mantem       = new FuzzySet(-0.3, 0.0, 0.0, 0.3);
  FuzzySet *diminuiPouco = new FuzzySet(-2.5, -1.5, -1.0, -0.4);
  FuzzySet *diminuiMuito = new FuzzySet(-8.0, -8.0, -5.0, -3.0);

  deltaPwm->addFuzzySet(aumentaMuito);
  deltaPwm->addFuzzySet(aumentaPouco);
  deltaPwm->addFuzzySet(mantem);
  deltaPwm->addFuzzySet(diminuiPouco);
  deltaPwm->addFuzzySet(diminuiMuito);
  fuzzy->addFuzzyOutput(deltaPwm);

  // 3. REGRAS DE INFERÊNCIA (Mamdani)
  FuzzyRuleAntecedent *seErroNG = new FuzzyRuleAntecedent();
  seErroNG->joinSingle(erroNegGrande);
  FuzzyRuleConsequent *entaoAM = new FuzzyRuleConsequent();
  entaoAM->addOutput(aumentaMuito);
  FuzzyRule *regra1 = new FuzzyRule(1, seErroNG, entaoAM);
  fuzzy->addFuzzyRule(regra1);

  FuzzyRuleAntecedent *seErroNP = new FuzzyRuleAntecedent();
  seErroNP->joinSingle(erroNegPequeno);
  FuzzyRuleConsequent *entaoAP = new FuzzyRuleConsequent();
  entaoAP->addOutput(aumentaPouco);
  FuzzyRule *regra2 = new FuzzyRule(2, seErroNP, entaoAP);
  fuzzy->addFuzzyRule(regra2);

  FuzzyRuleAntecedent *seErroZ = new FuzzyRuleAntecedent();
  seErroZ->joinSingle(erroZero);
  FuzzyRuleConsequent *entaoM = new FuzzyRuleConsequent();
  entaoM->addOutput(mantem);
  FuzzyRule *regra3 = new FuzzyRule(3, seErroZ, entaoM);
  fuzzy->addFuzzyRule(regra3);

  FuzzyRuleAntecedent *seErroPP = new FuzzyRuleAntecedent();
  seErroPP->joinSingle(erroPosPequeno);
  FuzzyRuleConsequent *entaoDP = new FuzzyRuleConsequent();
  entaoDP->addOutput(diminuiPouco);
  FuzzyRule *regra4 = new FuzzyRule(4, seErroPP, entaoDP);
  fuzzy->addFuzzyRule(regra4);

  FuzzyRuleAntecedent *seErroPG = new FuzzyRuleAntecedent();
  seErroPG->joinSingle(erroPosGrande);
  FuzzyRuleConsequent *entaoDM = new FuzzyRuleConsequent();
  entaoDM->addOutput(diminuiMuito);
  FuzzyRule *regra5 = new FuzzyRule(5, seErroPG, entaoDM);
  fuzzy->addFuzzyRule(regra5);
}

double calcularFuzzy(double leitura_ldr, double setpoint) {
  float erro = setpoint - leitura_ldr;
  fuzzy->setInput(1, erro);
  fuzzy->fuzzify();
  float delta = fuzzy->defuzzify(1);

  pwm_fuzzy = pwm_fuzzy + delta;
  
  if (pwm_fuzzy > 255) pwm_fuzzy = 255;
  if (pwm_fuzzy < 0) pwm_fuzzy = 0;

  return pwm_fuzzy;
}


void loop() {
  webSocket.loop();
  
  // 1. CAPTAÇÃO DE ALTA PRECISÃO (Oversampling 16x + Média Aritmética)
  // Elimina o ruído térmico/eletromagnético do ADC do ESP32 sem distorcer a dinâmica temporal da planta
  long soma_leituras = 0;
  for (int i = 0; i < 16; i++) {
    soma_leituras += analogRead(LDR);
    delayMicroseconds(50); // Espaçamento temporal para cancelar ruídos de chaveamento
  }
  float leitura_oversampled = (float)soma_leituras / 16.0;

  // 2. APLICAÇÃO DO FILTRO DIGITAL SELECIONADO NA INTERFACE
  switch (filter_type) {
    case 1:
      // Filtro 1: IIR Exponencial Passa-Baixas (EMA - alpha=0.35)
      // Preserva a inclinação real da resposta ao degrau da planta LDR-LED
      leitura_filtrada = (alpha_iir * leitura_oversampled) + ((1.0 - alpha_iir) * leitura_filtrada);
      break;

    case 2: {
      // Filtro 2: Média Móvel Deslizante (FIR - 16 amostras em buffer circular)
      // Excelente atenuação de flutuações e ruídos estocásticos de 60Hz
      buffer_mm[idx_mm] = leitura_oversampled;
      idx_mm = (idx_mm + 1) % NUM_AMOSTRAS_MM;
      float soma_mm = 0;
      for (int i = 0; i < NUM_AMOSTRAS_MM; i++) {
        soma_mm += buffer_mm[i];
      }
      leitura_filtrada = soma_mm / (float)NUM_AMOSTRAS_MM;
      break;
    }


    default:
      leitura_filtrada = leitura_oversampled;
      break;
  }
  Input = leitura_filtrada;

  if (power) {
    // 2. SELEÇÃO DO CONTROLADOR
    switch (control_type) {
      case 0: // MALHA ABERTA (Manual PWM direto - Faixa Plena do LED 0 a 255, sem recalibração)
        if (has_manual_pwm) {
          u_real = pwm_manual;
        } else {
          u_real = (setpoint_info / 100.0) * 255.0;
        }
        break;

      case 1: // PID Clássico
        myPID.Compute();
        break;

      case 2: // ESPAÇO DE ESTADOS (LQI)
        u_real = calcularEspacoEstados(Input, SetPoint);
        break;

      case 3: // LÓGICA FUZZY
        u_real = calcularFuzzy(Input, SetPoint);
        break;

    }

    if (u_real > 255) u_real = 255;
    if (u_real < 0) u_real = 0;
    analogWrite(LED, u_real);
    
  } else {
    // Sistema desligado: reseta atuador e acumuladores integrais
    u_real = 0;
    analogWrite(LED, 0);
    estado_integral_ss = 0.0;
    pwm_fuzzy = 0.0;
  }

  // 3. ENVIO CONTÍNUO (Mantém o gráfico ativo mesmo com o sistema desligado)
  if (millis() - lastSendTime >= sendInterval) {
    lastSendTime = millis();
    
    Serial.print("SetPoint:"); Serial.print(SetPoint);
    Serial.print(",Entrada:"); Serial.print(Input);
    Serial.print(",Lux:");     Serial.print(calcularLuxPorResistencia(Input), 1);
    Serial.print(",Saida:");   Serial.println(u_real);
    
    enviarTemperatura(Input, u_real);
  }
  
  delay(20);
}
