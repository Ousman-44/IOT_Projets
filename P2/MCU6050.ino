#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

// Bibliotheque Edge Impulse : adapter le nom
#include <Detection_Chute_inferencing.h>

// =====================================================
// CONFIGURATION WIFI ET MQTT
// =====================================================

const char* WIFI_SSID = "iot";
const char* WIFI_MDP = "iotisis;";

const char* MQTT_SERVEUR = "172.18.32.45";
const int MQTT_PORT = 1883;

// Topics MQTT
#define T_COORDONNEES "MCU6050/coordonnees"
#define T_CHUTE "tinyml/MCU6050/chute"
#define T_REPOS "tinyml/MCU6050/repos"
#define T_ACTIVITE "tinyml/MCU6050/activite"

// =====================================================
// CONFIGURATION MPU6050
// =====================================================

#define PIN_SDA 21
#define PIN_SCL 22

// false : acceleration en m/s2
// true  : acceleration en g
const bool MODELE_EN_G = false;

Adafruit_MPU6050 mpu;

WiFiClient clientWifi;
PubSubClient mqtt(clientWifi);

// =====================================================
// CONFIGURATION TINYML
// =====================================================

static_assert(
    EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME == 3,
    "Le modele doit utiliser trois axes X Y Z"
);

// Buffer contenant une fenetre complete
static float buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];

// =====================================================
// STRUCTURES DE DONNEES
// =====================================================

struct Coordonnees {
    float x;
    float y;
    float z;
    unsigned long temps;
};

struct Prediction {
    float scores[3];
    int meilleureClasse;
    float inferenceMs;
    unsigned long dspMs;
    unsigned long classificationMs;
};

// Files de communication entre les taches
QueueHandle_t fileCoordonnees;
QueueHandle_t filePrediction;

// Noms utilises pour les publications MQTT
const char* classes[] = {
    "chute",
    "repos",
    "activite"
};

// Noms reels des classes Edge Impulse
const char* classesModele[] = {
    "chute_detresse",
    "repos_normal",
    "activite_normale"
};

const char* topics[] = {
    T_CHUTE,
    T_REPOS,
    T_ACTIVITE
};

// =====================================================
// PUBLICATION DES COORDONNEES
// =====================================================

void publierCoordonnees(Coordonnees c) {

    char message[200];

    snprintf(
        message,
        sizeof(message),
        "{\"x\":%.4f,\"y\":%.4f,\"z\":%.4f,"
        "\"uptime_ms\":%lu}",
        c.x,
        c.y,
        c.z,
        c.temps
    );

    mqtt.publish(T_COORDONNEES, message);
}

// =====================================================
// PUBLICATION DES PREDICTIONS
// =====================================================

void publierPrediction(Prediction p) {

    char message[384];

    for (int i = 0; i < 3; i++) {

        snprintf(
            message,
            sizeof(message),
            "{\"source\":\"MCU6050\","
            "\"classe\":\"%s\","
            "\"classe_modele\":\"%s\","
            "\"confiance\":%.4f,"
            "\"predite\":%s,"
            "\"classe_predite\":\"%s\","
            "\"inference_ms\":%.3f,"
            "\"dsp_ms\":%lu,"
            "\"classification_ms\":%lu}",

            classes[i],
            classesModele[i],
            p.scores[i],

            i == p.meilleureClasse
                ? "true"
                : "false",

            classes[p.meilleureClasse],
            p.inferenceMs,
            p.dspMs,
            p.classificationMs
        );

        bool succes = mqtt.publish(
            topics[i],
            message
        );

        Serial.printf(
            "Publication [%s] : %s\n",
            topics[i],
            succes ? "OK" : "ECHEC"
        );
    }
}

// =====================================================
// TACHE WIFI ET MQTT
// =====================================================

void tacheMQTT(void* parametre) {

    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);

    WiFi.begin(WIFI_SSID, WIFI_MDP);

    mqtt.setServer(MQTT_SERVEUR, MQTT_PORT);
    mqtt.setSocketTimeout(2);
    mqtt.setKeepAlive(15);
    mqtt.setBufferSize(512);

    String idClient = "ESP32-MPU6050-";
    idClient += WiFi.macAddress();
    idClient.replace(":", "");

    unsigned long dernierEssai = 0;

    bool wifiAvant = false;

    Coordonnees c;
    Prediction p;

    for (;;) {

        bool wifiOK =
            WiFi.status() == WL_CONNECTED;

        if (wifiOK && !wifiAvant) {

            Serial.print("WiFi connecte, IP : ");
            Serial.println(WiFi.localIP());
        }

        if (!wifiOK && wifiAvant) {
            Serial.println("WiFi deconnecte");
        }

        wifiAvant = wifiOK;

        // Connexion MQTT toutes les 5 secondes
        if (wifiOK &&
            !mqtt.connected() &&
            millis() - dernierEssai >= 5000) {

            dernierEssai = millis();

            Serial.println("Connexion MQTT...");

            if (mqtt.connect(idClient.c_str())) {

                Serial.println("MQTT connecte !");
            }
            else {

                Serial.printf(
                    "Erreur MQTT : %d\n",
                    mqtt.state()
                );
            }
        }

        if (wifiOK && mqtt.connected()) {

            mqtt.loop();

            // Publication prioritaire des predictions
            if (xQueueReceive(
                    filePrediction,
                    &p,
                    0) == pdTRUE) {

                publierPrediction(p);
            }

            // Publication des coordonnees
            if (xQueueReceive(
                    fileCoordonnees,
                    &c,
                    0) == pdTRUE) {

                publierCoordonnees(c);
            }
        }
        else {

            // Eviter l'accumulation des anciennes mesures
            xQueueReceive(fileCoordonnees, &c, 0);
        }

        delay(5);
    }
}

// =====================================================
// ACQUISITION D'UNE FENETRE
// =====================================================

bool acquerirFenetre() {

    const uint32_t intervalleUs =
        (uint32_t)(EI_CLASSIFIER_INTERVAL_MS * 1000);

    uint32_t prochainEchantillon = micros();

    static unsigned long dernierePublication = 0;

    for (size_t i = 0;
         i < EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
         i += 3) {

        // Respect de la frequence du modele
        while ((int32_t)(
                    prochainEchantillon - micros()) > 0) {

            int32_t restant =
                prochainEchantillon - micros();

            if (restant > 2000) {

                delay(1);
            }
            else if (restant > 0) {

                delayMicroseconds(restant);
            }
        }

        // Lecture du capteur
        sensors_event_t a, g, temperature;

        if (!mpu.getEvent(&a, &g, &temperature)) {

            Serial.println("Erreur lecture MPU6050");

            return false;
        }

        // Adaptation de l'unite d'acceleration
        float facteur =
            MODELE_EN_G
            ? (1.0f / 9.80665f)
            : 1.0f;

        float x = a.acceleration.x * facteur;
        float y = a.acceleration.y * facteur;
        float z = a.acceleration.z * facteur;

        // Stockage des trois axes dans le buffer
        buffer[i]     = x;
        buffer[i + 1] = y;
        buffer[i + 2] = z;

        // Publication des donnees brutes toutes les 100 ms
        if (millis() - dernierePublication >= 100) {

            dernierePublication = millis();

            Coordonnees c;

            c.x = x;
            c.y = y;
            c.z = z;
            c.temps = millis();

            xQueueSend(fileCoordonnees, &c, 0);
        }

        prochainEchantillon += intervalleUs;

        // Detection d'un retard excessif
        if ((int32_t)(
                micros() - prochainEchantillon)
                > (int32_t)intervalleUs) {

            Serial.println("Retard echantillonnage");

            return false;
        }
    }

    return true;
}

// =====================================================
// INFERENCE TINYML
// =====================================================

void executerTinyML() {

    signal_t signal;

    int erreur = numpy::signal_from_buffer(
        buffer,
        EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE,
        &signal
    );

    if (erreur != 0) {

        Serial.println("Erreur creation du signal");

        return;
    }

    ei_impulse_result_t result = {0};

    // Debut de la mesure du temps d'inference
    uint32_t debut = micros();

    // Execution locale du modele sur l'ESP32
    EI_IMPULSE_ERROR res =
        run_classifier(&signal, &result, false);

    // Fin de la mesure
    uint32_t fin = micros();

    // Conversion des microsecondes en millisecondes
    float dureeMs = (fin - debut) / 1000.0f;

    if (res != EI_IMPULSE_OK) {

        Serial.printf("Erreur TinyML : %d\n", res);

        return;
    }

    Prediction p = {};

    bool trouvees[3] = {
        false,
        false,
        false
    };

    Serial.println();
    Serial.println("================================");
    Serial.println("RESULTATS TINYML");
    Serial.println("================================");

    // Lecture des resultats du modele
    for (size_t i = 0;
         i < EI_CLASSIFIER_LABEL_COUNT;
         i++) {

        String label =
            result.classification[i].label;

        label.trim();
        label.toLowerCase();

        float confiance =
            result.classification[i].value;

        Serial.printf(
            "%s : %.2f %%\n",
            label.c_str(),
            confiance * 100.0f
        );

        // Classe CHUTE
        if (label == "chute_detresse") {

            p.scores[0] = confiance;
            trouvees[0] = true;
        }

        // Classe REPOS
        else if (label == "repos_normal") {

            p.scores[1] = confiance;
            trouvees[1] = true;
        }

        // Classe ACTIVITE
        else if (label == "activite_normale") {

            p.scores[2] = confiance;
            trouvees[2] = true;
        }
    }

    // Verification des classes
    if (!trouvees[0] ||
        !trouvees[1] ||
        !trouvees[2]) {

        Serial.println(
            "Noms des classes Edge Impulse incorrects"
        );

        return;
    }

    // Recherche de la classe la plus probable
    p.meilleureClasse = 0;

    for (int i = 1; i < 3; i++) {

        if (p.scores[i] >
            p.scores[p.meilleureClasse]) {

            p.meilleureClasse = i;
        }
    }

    // Recuperation des temps de calcul
    p.inferenceMs = dureeMs;
    p.dspMs = result.timing.dsp;
    p.classificationMs = result.timing.classification;

    // =================================================
    // AFFICHAGE SUR LE MONITEUR SERIE
    // =================================================

    Serial.println("--------------------------------");

    Serial.printf(
        "Classe predite : %s\n",
        classesModele[p.meilleureClasse]
    );

    Serial.printf(
        "Confiance : %.2f %%\n",
        p.scores[p.meilleureClasse] * 100.0f
    );

    Serial.printf(
        "Temps inference total : %.3f ms\n",
        p.inferenceMs
    );

    Serial.printf(
        "Temps traitement du signal : %lu ms\n",
        p.dspMs
    );

    Serial.printf(
        "Temps classification : %lu ms\n",
        p.classificationMs
    );

    // Detection critique locale pour affichage
    if (p.meilleureClasse == 0 &&
        p.scores[0] >= 0.85f) {

        Serial.println("[ALERTE] Chute detectee !");
    }

    Serial.println("================================");

    // Transmission a la tache MQTT
    xQueueOverwrite(filePrediction, &p);
}

// =====================================================
// INITIALISATION
// =====================================================

void setup() {

    Serial.begin(115200);
    delay(1000);

    Serial.println("================================");
    Serial.println("MPU6050 + TINYML + MQTT");
    Serial.println("================================");

    // Initialisation I2C
    Wire.begin(PIN_SDA, PIN_SCL, 100000);

    // Initialisation du MPU6050
    if (!mpu.begin(0x68, &Wire)) {

        Serial.println("MPU6050 non detecte");

        while (true) {
            delay(1000);
        }
    }

    Serial.println("MPU6050 connecte");

    // Doit correspondre aux donnees d'entrainement
    mpu.setAccelerometerRange(
        MPU6050_RANGE_8_G
    );

    Serial.printf(
        "Frequence : %.2f Hz\n",
        1000.0 / EI_CLASSIFIER_INTERVAL_MS
    );

    Serial.printf(
        "Taille du buffer : %u valeurs\n",
        (unsigned int)EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE
    );

    Serial.printf(
        "Duree fenetre : %.2f ms\n",
        (double)(
            EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE / 3
        ) * EI_CLASSIFIER_INTERVAL_MS
    );

    // Creation des files
    fileCoordonnees =
        xQueueCreate(64, sizeof(Coordonnees));

    filePrediction =
        xQueueCreate(1, sizeof(Prediction));

    if (!fileCoordonnees ||
        !filePrediction) {

        Serial.println("Erreur allocation memoire");

        while (true) {
            delay(1000);
        }
    }

    // Lancement du WiFi et MQTT en parallele
    if (xTaskCreate(
            tacheMQTT,
            "MQTT",
            6144,
            nullptr,
            1,
            nullptr) != pdPASS) {

        Serial.println("Erreur creation tache MQTT");

        while (true) {
            delay(1000);
        }
    }
}

// =====================================================
// BOUCLE PRINCIPALE
// =====================================================

void loop() {

    // 1. Acquisition du signal
    if (acquerirFenetre()) {

        // 2. Inference TinyML
        executerTinyML();
    }
    else {

        delay(10);
    }

    delay(1);
}
