#include <WiFi.h>
#include <PubSubClient.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <ECG-AD8232_inferencing.h>

// Wi-Fi / MQTT
const char* WIFI_SSID = "iot";
const char* WIFI_MDP = "iotisis;";
const char* MQTT_SERVEUR = "172.18.32.45";
const int MQTT_PORT = 1883;

#define PIN_ECG 34
#define PIN_LO_PLUS 25
#define PIN_LO_MOINS 26

#define T_ECG "AD8232/ECG"
#define T_ETAT "AD8232/etat"
#define T_LO_PLUS "AD8232/LOplus"
#define T_LO_MOINS "AD8232/LOmoins"
#define T_COURSE "tinyml/AD8232/course"
#define T_MARCHE "tinyml/AD8232/marche"
#define T_REPOS "tinyml/AD8232/repos"

const char* classes[] = {"course", "marche", "repos"};
const char* topics[] = {T_COURSE, T_MARCHE, T_REPOS};

static_assert(EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME == 1,
              "Le modele doit utiliser un canal ECG");
static float buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];

WiFiClient clientWifi;
PubSubClient mqtt(clientWifi);

struct Etat {
    bool loPlus;
    bool loMoins;
};
struct Prediction {
    float scores[3];
    int meilleureClasse;
    float inferenceMs;
    unsigned long dspMs;
    unsigned long classificationMs;
};
QueueHandle_t fileECG, fileEtat, filePrediction;

Etat lireEtat() {
    return {digitalRead(PIN_LO_PLUS) == HIGH,
            digitalRead(PIN_LO_MOINS) == HIGH};
}

bool deconnecte(Etat e) {
    return e.loPlus || e.loMoins;
}

void publierEtat(Etat e) {
    mqtt.publish(T_ETAT, deconnecte(e) ? "deconnecte" : "connecte", true);
    mqtt.publish(T_LO_PLUS, e.loPlus ? "1" : "0", true);
    mqtt.publish(T_LO_MOINS, e.loMoins ? "1" : "0", true);
}

void publierPrediction(const Prediction& p) {
    char message[384];
    for (int i = 0; i < 3; i++) {
        snprintf(message, sizeof(message),
                 "{\"source\":\"AD8232\","
                 "\"classe\":\"%s\","
                 "\"classe_modele\":\"%s\","
                 "\"confiance\":%.4f,"
                 "\"predite\":%s,"
                 "\"classe_predite\":\"%s\","
                 "\"inference_ms\":%.3f,"
                 "\"dsp_ms\":%lu,"
                 "\"classification_ms\":%lu}",
                 classes[i], classes[i], p.scores[i],
                 i == p.meilleureClasse ? "true" : "false",
                 classes[p.meilleureClasse],
                 p.inferenceMs, p.dspMs, p.classificationMs);
        bool succes = mqtt.publish(topics[i], message);
        Serial.printf("Publication [%s] : %s\n",
                      topics[i], succes ? "OK" : "ECHEC");
    }
}

void tacheMQTT(void*) {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_MDP);

    mqtt.setServer(MQTT_SERVEUR, MQTT_PORT);
    mqtt.setSocketTimeout(2);
    mqtt.setKeepAlive(15);
    if (!mqtt.setBufferSize(512))
        Serial.println("Erreur allocation buffer MQTT");

    String idClient = "ESP32-AD8232-" + WiFi.macAddress();
    idClient.replace(":", "");

    unsigned long dernierEssai = millis() - 5000;
    bool wifiAvant = false, etatAEnvoyer = true;
    Etat etat = lireEtat();
    int valeur;
    Prediction p;

    for (;;) {
        Etat nouveau;
        if (xQueueReceive(fileEtat, &nouveau, 0) == pdTRUE) {
            if (nouveau.loPlus != etat.loPlus || nouveau.loMoins != etat.loMoins)
                etatAEnvoyer = true;
            etat = nouveau;
        }

        bool wifiOK = WiFi.status() == WL_CONNECTED;
        if (wifiOK && !wifiAvant) {
            Serial.print("WiFi connecte, IP : ");
            Serial.println(WiFi.localIP());
        }
        if (!wifiOK && wifiAvant) Serial.println("WiFi deconnecte");
        wifiAvant = wifiOK;

        if (wifiOK && !mqtt.connected() &&
            millis() - dernierEssai >= 5000) {
            dernierEssai = millis();
            if (mqtt.connect(idClient.c_str())) {
                Serial.println("MQTT connecte !");
                etatAEnvoyer = true;
            } else {
                Serial.printf("Erreur MQTT : %d\n", mqtt.state());
            }
        }

        if (wifiOK && mqtt.connected()) {
            mqtt.loop();
            if (etatAEnvoyer) {
                publierEtat(etat);
                etatAEnvoyer = false;
            }
            if (xQueueReceive(filePrediction, &p, 0) == pdTRUE &&
                !deconnecte(lireEtat())) {
                publierPrediction(p);
            }
            for (int i = 0; i < 16 &&
                 xQueueReceive(fileECG, &valeur, 0) == pdTRUE; i++) {
                if (!deconnecte(lireEtat())) {
                    char message[16];
                    snprintf(message, sizeof(message), "%d", valeur);
                    mqtt.publish(T_ECG, message);
                }
            }
        } else {
            // Eviter l'accumulation des anciens echantillons.
            while (xQueueReceive(fileECG, &valeur, 0) == pdTRUE) {}
        }
        delay(1);
    }
}

bool acquerirFenetre() {
    const uint32_t intervalleUs =
        (uint32_t)(EI_CLASSIFIER_INTERVAL_MS * 1000);
    uint32_t prochain = micros();

    for (size_t i = 0; i < EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE; i++) {
        while ((int32_t)(prochain - micros()) > 0) {
            int32_t restant = (int32_t)(prochain - micros());
            if (restant > 2000) delay(1);
            else if (restant > 0) delayMicroseconds(restant);
        }

        Etat e = lireEtat();
        xQueueOverwrite(fileEtat, &e);
        if (deconnecte(e)) {
            xQueueReset(filePrediction);
            return false;
        }

        int valeur = analogRead(PIN_ECG);
        buffer[i] = (float)valeur;
        xQueueSend(fileECG, &valeur, 0);

        prochain += intervalleUs;
        if ((int32_t)(micros() - prochain) > (int32_t)intervalleUs) {
            Serial.println("Retard echantillonnage");
            return false;
        }
    }
    return true;
}

void executerTinyML() {
    signal_t signal;
    if (numpy::signal_from_buffer(buffer,
            EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE, &signal) != 0) {
        Serial.println("Erreur creation du signal");
        return;
    }

    ei_impulse_result_t result = {};
    uint32_t debut = micros();
    EI_IMPULSE_ERROR res = run_classifier(&signal, &result, false);
    float dureeMs = (micros() - debut) / 1000.0f;

    if (res != EI_IMPULSE_OK) {
        Serial.printf("Erreur TinyML : %d\n", res);
        return;
    }

    Etat e = lireEtat();
    xQueueOverwrite(fileEtat, &e);
    if (deconnecte(e)) return;

    Prediction p = {};
    bool trouvees[3] = {false, false, false};

    Serial.println("\n=== RESULTATS TINYML AD8232 ===");
    for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
        String label = result.classification[i].label;
        label.trim();
        label.toLowerCase();
        float confiance = result.classification[i].value;

        Serial.printf("%s : %.2f %%\n", label.c_str(), confiance * 100.0f);
        for (int j = 0; j < 3; j++) {
            if (label == classes[j]) {
                p.scores[j] = confiance;
                trouvees[j] = true;
            }
        }
    }
    if (!trouvees[0] || !trouvees[1] || !trouvees[2]) {
        Serial.println("Noms des classes Edge Impulse incorrects");
        return;
    }

    p.meilleureClasse = 0;
    for (int i = 1; i < 3; i++)
        if (p.scores[i] > p.scores[p.meilleureClasse])
            p.meilleureClasse = i;

    p.inferenceMs = dureeMs;
    p.dspMs = result.timing.dsp;
    p.classificationMs = result.timing.classification;

    Serial.printf("Classe predite : %s\n", classes[p.meilleureClasse]);
    Serial.printf("Confiance : %.2f %%\n", p.scores[p.meilleureClasse] * 100.0f);
    Serial.printf("Temps inference total : %.3f ms\n", p.inferenceMs);
    Serial.printf("Temps traitement du signal : %lu ms\n", p.dspMs);
    Serial.printf("Temps classification : %lu ms\n", p.classificationMs);

    xQueueOverwrite(filePrediction, &p);
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("=== AD8232 + TINYML + MQTT ===");
    pinMode(PIN_LO_PLUS, INPUT);
    pinMode(PIN_LO_MOINS, INPUT);
    analogReadResolution(12);

    Serial.printf("Frequence : %.2f Hz\n", 1000.0 / EI_CLASSIFIER_INTERVAL_MS);
    Serial.printf("Taille du buffer : %u valeurs\n",
                  (unsigned int)EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE);

    fileECG = xQueueCreate(128, sizeof(int));
    fileEtat = xQueueCreate(1, sizeof(Etat));
    filePrediction = xQueueCreate(1, sizeof(Prediction));

    if (!fileECG || !fileEtat || !filePrediction) {
        Serial.println("Erreur allocation memoire");
        while (true) delay(1000);
    }

    Etat e = lireEtat();
    xQueueOverwrite(fileEtat, &e);
    if (xTaskCreate(tacheMQTT, "MQTT", 6144, nullptr, 1, nullptr) != pdPASS) {
        Serial.println("Erreur creation tache MQTT");
        while (true) delay(1000);
    }
}

void loop() {
    if (acquerirFenetre()) executerTinyML();
    else delay(20);
    delay(1);
}
