
#include <WiFi.h>
#include <PubSubClient.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

// A REMPLACER par ta bibliotheque Edge Impulse ECG
#include <ECG-AD8232_inferencing.h>

// =====================================================
// CONFIGURATION WIFI ET MQTT
// =====================================================

const char* WIFI_SSID = "iot";
const char* WIFI_MDP = "iotisis;";

const char* MQTT_SERVEUR = "172.18.32.45";
const int MQTT_PORT = 1883;

// Topics classiques AD8232
#define T_ECG       "AD8232/ECG"
#define T_ETAT      "AD8232/etat"
#define T_LO_PLUS   "AD8232/LOplus"
#define T_LO_MOINS  "AD8232/LOmoins"

// Topics TinyML
#define T_COURSE    "tinyml/prediction/course"
#define T_MARCHE    "tinyml/prediction/marche"
#define T_REPOS     "tinyml/prediction/repos"

// =====================================================
// CONFIGURATION AD8232
// =====================================================

#define PIN_ECG       34
#define PIN_LO_PLUS   25
#define PIN_LO_MOINS  26

WiFiClient clientWifi;
PubSubClient mqtt(clientWifi);

// =====================================================
// CONFIGURATION TINYML
// =====================================================

// Le modele ECG doit utiliser un seul axe
static_assert(
    EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME == 1,
    "Le modele doit utiliser un seul signal ECG"
);

// Buffer contenant une fenetre ECG
static float buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];

// =====================================================
// STRUCTURES DE DONNEES
// =====================================================

struct MesureECG {
    int valeur;
    unsigned long temps;
};

struct EtatECG {
    bool loPlus;
    bool loMoins;
    bool connecte;
};

struct Prediction {
    float scores[3];
    int meilleureClasse;
    float inferenceMs;
    unsigned long dspMs;
    unsigned long classificationMs;
};

// Files de communication entre les taches
QueueHandle_t fileECG;
QueueHandle_t fileEtat;
QueueHandle_t filePrediction;

// Classes Edge Impulse
const char* classes[] = {
    "course",
    "marche",
    "repos"
};

// Topics correspondants
const char* topics[] = {
    T_COURSE,
    T_MARCHE,
    T_REPOS
};

// =====================================================
// PUBLICATION DU SIGNAL ECG BRUT
// =====================================================

void publierECG(MesureECG m) {

    char message[20];

    snprintf(
        message,
        sizeof(message),
        "%d",
        m.valeur
    );

    mqtt.publish(T_ECG, message);
}

// =====================================================
// PUBLICATION DE L'ETAT DU CAPTEUR
// =====================================================

void publierEtat(EtatECG e) {

    mqtt.publish(
        T_ETAT,
        e.connecte
            ? "connecte"
            : "deconnecte",
        true
    );

    mqtt.publish(
        T_LO_PLUS,
        e.loPlus ? "1" : "0",
        true
    );

    mqtt.publish(
        T_LO_MOINS,
        e.loMoins ? "1" : "0",
        true
    );
}

// =====================================================
// PUBLICATION DES PREDICTIONS TINYML
// =====================================================

void publierPrediction(Prediction p) {

    char message[384];

    for (int i = 0; i < 3; i++) {

        snprintf(
            message,
            sizeof(message),

            "{\"source\":\"AD8232\","
            "\"classe\":\"%s\","
            "\"confiance\":%.4f,"
            "\"predite\":%s,"
            "\"classe_predite\":\"%s\","
            "\"inference_ms\":%.3f,"
            "\"dsp_ms\":%lu,"
            "\"classification_ms\":%lu}",

            classes[i],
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

    // Identifiant MQTT unique
    String idClient = "ESP32-AD8232-";

    idClient += WiFi.macAddress();
    idClient.replace(":", "");

    unsigned long dernierEssai = 0;

    bool wifiAvant = false;
    bool etatConnu = false;
    bool capteurConnecte = false;

    MesureECG m;
    EtatECG e;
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

            // Publication prioritaire de l'etat
            if (xQueueReceive(
                    fileEtat,
                    &e,
                    0) == pdTRUE) {

                etatConnu = true;
                capteurConnecte = e.connecte;

                publierEtat(e);
            }

            // Publication des predictions
            if (xQueueReceive(
                    filePrediction,
                    &p,
                    0) == pdTRUE) {

                if (etatConnu && capteurConnecte) {

                    publierPrediction(p);
                }
            }

            // Publication des mesures ECG
            // Plusieurs mesures par passage pour
            // limiter l'accumulation dans la file
            for (int i = 0; i < 32; i++) {

                if (xQueueReceive(
                        fileECG,
                        &m,
                        0) != pdTRUE) {

                    break;
                }

                publierECG(m);
            }
        }
        else {

            // Eviter l'accumulation des anciennes mesures
            xQueueReset(fileECG);
            xQueueReset(filePrediction);

            etatConnu = false;
        }

        delay(1);
    }
}

// =====================================================
// VERIFICATION DES ELECTRODES
// =====================================================

bool verifierElectrodes() {

    EtatECG e;

    e.loPlus =
        digitalRead(PIN_LO_PLUS) == HIGH;

    e.loMoins =
        digitalRead(PIN_LO_MOINS) == HIGH;

    e.connecte =
        !e.loPlus && !e.loMoins;

    static int etatAvant = -1;
    static unsigned long dernierEnvoi = 0;

    int etatActuel = e.connecte ? 1 : 0;

    // Publication au changement d'etat
    // ou toutes les secondes
    if (etatActuel != etatAvant ||
        millis() - dernierEnvoi >= 1000) {

        if (etatActuel != etatAvant) {

            if (e.connecte) {

                Serial.println(
                    "Electrodes connectees"
                );
            }
            else {

                Serial.println(
                    "[ERREUR] Electrodes deconnectees"
                );
            }
        }

        dernierEnvoi = millis();
        etatAvant = etatActuel;

        xQueueOverwrite(fileEtat, &e);
    }

    return e.connecte;
}

// =====================================================
// ACQUISITION D'UNE FENETRE ECG
// =====================================================

bool acquerirFenetre() {

    const uint32_t intervalleUs =
        (uint32_t)(EI_CLASSIFIER_INTERVAL_MS * 1000);

    uint32_t prochainEchantillon = micros();

    for (size_t i = 0;
         i < EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
         i++) {

        // Respect de la frequence Edge Impulse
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

        // Verification des electrodes
        if (!verifierElectrodes()) {

            // Annulation de cette fenetre
            xQueueReset(filePrediction);

            return false;
        }

        // Acquisition du signal analogique
        int valeurECG = analogRead(PIN_ECG);

        // Stockage dans la fenetre TinyML
        buffer[i] = (float)valeurECG;

        // Envoi de la mesure brute a la tache MQTT
        MesureECG m;

        m.valeur = valeurECG;
        m.temps = millis();

        // Aucun blocage si la file est pleine
        xQueueSend(fileECG, &m, 0);

        prochainEchantillon += intervalleUs;

        // Verification du respect de la cadence
        if ((int32_t)(
                micros() - prochainEchantillon)
                > (int32_t)intervalleUs) {

            Serial.println(
                "Retard echantillonnage"
            );

            return false;
        }
    }

    return true;
}

// =====================================================
// INFERENCE TINYML
// =====================================================

void executerTinyML() {

    // Ne pas classifier si les electrodes sont deconnectees
    if (!verifierElectrodes()) {

        return;
    }

    signal_t signal;

    int erreur = numpy::signal_from_buffer(
        buffer,
        EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE,
        &signal
    );

    if (erreur != 0) {

        Serial.println(
            "Erreur creation du signal ECG"
        );

        return;
    }

    ei_impulse_result_t result = {0};

    // Debut de la mesure du temps d'inference
    uint32_t debut = micros();

    // Execution du modele directement sur l'ESP32
    EI_IMPULSE_ERROR res =
        run_classifier(&signal, &result, false);

    // Fin de la mesure
    uint32_t fin = micros();

    // Conversion en millisecondes
    float dureeMs =
        (fin - debut) / 1000.0f;

    if (res != EI_IMPULSE_OK) {

        Serial.printf(
            "Erreur TinyML : %d\n",
            res
        );

        return;
    }

    // Reverification apres inference
    if (!verifierElectrodes()) {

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
    Serial.println("RESULTATS TINYML ECG");
    Serial.println("================================");

    // Lecture des predictions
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

        // Classe COURSE
        if (label == "course") {

            p.scores[0] = confiance;
            trouvees[0] = true;
        }

        // Classe MARCHE
        else if (label == "marche") {

            p.scores[1] = confiance;
            trouvees[1] = true;
        }

        // Classe REPOS
        else if (label == "repos") {

            p.scores[2] = confiance;
            trouvees[2] = true;
        }
    }

    // Verification des noms des classes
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

    p.dspMs =
        result.timing.dsp;

    p.classificationMs =
        result.timing.classification;

    // =================================================
    // AFFICHAGE SUR LE MONITEUR SERIE
    // =================================================

    Serial.println("--------------------------------");

    Serial.printf(
        "Classe predite : %s\n",
        classes[p.meilleureClasse]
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
    Serial.println("AD8232 + TINYML + MQTT");
    Serial.println("================================");

    // Configuration des broches ECG
    pinMode(PIN_ECG, INPUT);
    pinMode(PIN_LO_PLUS, INPUT);
    pinMode(PIN_LO_MOINS, INPUT);

    // Resolution analogique sur 12 bits
    analogReadResolution(12);

    Serial.println("AD8232 initialise");

    Serial.println("OUTPUT : GPIO 34");
    Serial.println("LO+ : GPIO 25");
    Serial.println("LO- : GPIO 26");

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
        (double)EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE
            * EI_CLASSIFIER_INTERVAL_MS
    );

    // Creation des files de communication
    fileECG =
        xQueueCreate(512, sizeof(MesureECG));

    fileEtat =
        xQueueCreate(1, sizeof(EtatECG));

    filePrediction =
        xQueueCreate(1, sizeof(Prediction));

    if (!fileECG ||
        !fileEtat ||
        !filePrediction) {

        Serial.println(
            "Erreur allocation memoire"
        );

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

        Serial.println(
            "Erreur creation tache MQTT"
        );

        while (true) {
            delay(1000);
        }
    }
}

// =====================================================
// BOUCLE PRINCIPALE
// =====================================================

void loop() {

    // 1. Acquisition du signal ECG
    if (acquerirFenetre()) {

        // 2. Inference TinyML
        executerTinyML();
    }
    else {

        delay(100);
    }

    delay(1);
}
