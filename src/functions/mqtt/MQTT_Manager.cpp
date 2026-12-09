#include "functions/mqtt/MQTT_Manager.h"
#include "Top_Lvl_Config.h"
#include "Prog_Config.h"
#include "functions/backend/Backend_Agent.h"
#include "functions/mqtt/MqttWrite.h"
#include <Preferences.h>
#include <cstring>

// ================= ĐỊNH NGHĨA CÁC ĐỐI TƯỢNG CẦN CHO KẾT NỐI =================
#include "hardware/Wifi_handler.h"
#include "hardware/Sim_handler.h"

namespace
{
  WiFiClient &wifiMqttClient()
  {
    static WiFiClient client;
    return client;
  }
}

namespace
{
  class MqttGsmClient : public TinyGsmClient
  {
  public:
    MqttGsmClient(TinyGsm &modem, uint8_t mux) : TinyGsmClient(modem, mux) {}
    using Print::write;

    size_t write(const uint8_t *data, size_t size) override
    {
      const auto sent = writeMqttChunks(data, size, [this](const uint8_t *part, size_t count)
                                        { return TinyGsmClient::write(part, count); });
      if (sent != size)
      {
        Serial.printf("[MQTT][ERROR] Modem short write: %u/%u bytes; reconnect required\n",
                      static_cast<unsigned>(sent), static_cast<unsigned>(size));
        // The broker may have received a packet prefix. Discard this TCP stream
        // so the next CONNECT starts a fresh MQTT frame boundary.
        TinyGsmClient::stop();
      }
      return sent;
    }
  };

  MqttGsmClient &gsmMqttClient()
  {
    static MqttGsmClient client(getModem(), 1);
    return client;
  }
  MqttGsmClient &gsmProbeClient()
  {
    static MqttGsmClient client(getModem(), 4);
    return client;
  }
  WiFiClient &wifiProbeClient()
  {
    static WiFiClient client;
    return client;
  }
}
PubSubClient &mqttClient()
{
  static PubSubClient client(wifiMqttClient());
  return client;
}

void initializeMqttGsmClients()
{
  (void)gsmMqttClient();
  (void)gsmProbeClient();
}


namespace
{
  String &mqttServerHost()
  {
    static String serverHost;
    return serverHost;
  }

  uint32_t &lastMqttConnectAttemptMs()
  {
    static uint32_t ms = 0;
    return ms;
  }
}

Client &activeMqttClient()
{
  return isWifiConnection() ? static_cast<Client &>(wifiMqttClient())
                            : static_cast<Client &>(gsmMqttClient());
}

// ================= ĐỊNH NGHĨA HÀM =================

/** @brief Implements mqttCallback. */
void mqttCallback(char *topic, byte *payload, unsigned int length)
{
  if (!topic || !payload || length == 0)
    return;
  if (handleRoverOtaMqttMessage(topic, payload, length))
    return;
  backendAgent().onMqttMessage(topic, payload, length);


}

/** @brief Implements probeMqttTransport. */
bool probeMqttTransport(bool useGsm)
{
  appPrefs().begin("myPrefs", true);
  auto host = appPrefs().getString("MQTT_SERVER", String(MQTT_SERVER));
  if (host.equalsIgnoreCase("aitogy.asia"))
    host = MQTT_SERVER;
  const uint16_t port = appPrefs().getUShort("MQTT_PORT", MQTT_PORT);
  const auto user = appPrefs().getString("MQTT_USER", String(MQTT_USER));
  const auto password = appPrefs().getString("MQTT_PASS", String(MQTT_PASS));
  appPrefs().end();

  Client &transport = useGsm ? static_cast<Client &>(gsmProbeClient())
                             : static_cast<Client &>(wifiProbeClient());
  PubSubClient probe(transport);
  probe.setServer(host.c_str(), port);
  probe.setSocketTimeout(3);
  if (!probe.setBufferSize(1024))
    return false;
  // TinyGSM connect timeout is seconds; WiFiClient uses milliseconds.
  const auto tcpReady = useGsm ? gsmProbeClient().connect(host.c_str(), port, 5)
                               : wifiProbeClient().connect(host.c_str(), port, 3000);
  // No LWT, publish or subscribe: this probe cannot change station status.
  const auto clientId = "net-probe-" + backendAgent().serial();
  const auto reachable = tcpReady && probe.connect(clientId.c_str(), user.c_str(), password.c_str());
  if (reachable)
    probe.disconnect();
  transport.stop();
  return reachable;
}

/** @brief Implements setupMQTT. */
int setupMQTT()
{
  mqttClient().setClient(activeMqttClient());
  if (!mqttClient().setBufferSize(16384))
  {
    Serial.println("[MQTT][ERROR] Cannot allocate 16384-byte MQTT buffer");
    return -1;
  }
  appPrefs().begin("myPrefs", false);
  mqttServerHost() = appPrefs().getString("MQTT_SERVER", String(MQTT_SERVER));
  if (mqttServerHost().equalsIgnoreCase("aitogy.asia"))
  {
    // Replace the retired aitogy.asia broker value; retain other stored hosts.
    mqttServerHost() = MQTT_SERVER;
    appPrefs().putString("MQTT_SERVER", mqttServerHost());
  }
  uint16_t mqttServerPort = appPrefs().getUShort("MQTT_PORT", MQTT_PORT);
  appPrefs().end();
  mqttClient().setServer(mqttServerHost().c_str(), mqttServerPort);
  mqttClient().setCallback(mqttCallback);
  return 0;
}

/** @brief Implements connectMQTT. */
int connectMQTT()
{
  if (!mqttClient().connected())
  {
    if (lastMqttConnectAttemptMs() != 0 && millis() - lastMqttConnectAttemptMs() < 5000UL)
    {
      return -1;
    }
    lastMqttConnectAttemptMs() = millis();
    Serial.println("\n[MQTT] Dang ket noi Broker...");
    auto clientId = "agent-" + backendAgent().serial() + "-" + String(random(0xffff), HEX);
    appPrefs().begin("myPrefs", false);
    auto mqttUser = appPrefs().getString("MQTT_USER", String(MQTT_USER));
    auto mqttPass = appPrefs().getString("MQTT_PASS", String(MQTT_PASS));
    appPrefs().end();
    const auto statusTopic = String("pi/devices/") + backendAgent().serial() + "/status";
    const auto lwtPayload = backendAgent().lwtPayload();
    if (mqttClient().connect(clientId.c_str(), mqttUser.c_str(), mqttPass.c_str(),
                     statusTopic.c_str(), 1, true, lwtPayload.c_str()))
    {
      Serial.println("[MQTT] Da ket noi thanh cong!");
      const auto commandTopic = String("pi/devices/") + backendAgent().serial() + "/command";
      const auto commandsTopic = String("pi/devices/") + backendAgent().serial() + "/commands";
      const auto commandSubSent = mqttClient().subscribe(commandTopic.c_str(), 1);
      const auto commandsSubSent = mqttClient().subscribe(commandsTopic.c_str(), 1);
      mqttClient().subscribe((String("pi/devices/") + backendAgent().serial() + "/control_ack").c_str(), 1);
      Serial.printf("[MQTT] SUBSCRIBE command=%s, commands=%s\n",
                    commandSubSent ? "OK" : "LOI", commandsSubSent ? "OK" : "LOI");
      backendAgent().onMqttConnected();
      return 0;
    }
    else
    {
      Serial.print("[MQTT] Loi rc=");
      Serial.print(mqttClient().state());
      Serial.println(" -> Thu lai sau 5s");
      backendAgent().onMqttDisconnected();
      return -1;
    }
  }
  return 0;
}

/** @brief Implements isMqttConnected. */
bool isMqttConnected()
{
  return mqttClient().connected();
}
