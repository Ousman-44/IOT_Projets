// =====================================================================
//  DIAGNOSTIC MPU6050 - ESP32 (SDA = IO21, SCL = IO22)
//  Ouvrir le Serial Monitor à 115200 bauds, puis appuyer sur EN/RESET.
//
//  Étapes :
//   1. Scan du bus I2C (liste toutes les adresses qui répondent)
//   2. Recherche du MPU à 0x68 puis 0x69
//   3. Lecture du registre WHO_AM_I (identifie le capteur / clone)
//   4. Réveil + configuration (±4 g, ±500 °/s)
//   5. Lecture en continu + compteur d'erreurs + verdict automatique
//
//  Conseil : faire le test une fois AVEC et une fois SANS l'ESP32 esclave
//  branché sur SDA/SCL, pour savoir si c'est lui qui bloque le bus.
// =====================================================================
#include <Arduino.h>
#include <Wire.h>

constexpr uint8_t SDA_PIN = 21;
constexpr uint8_t SCL_PIN = 22;

constexpr float ACC_LSB_PER_G   = 8192.0f; // ±4 g
constexpr float GYR_LSB_PER_DPS = 65.5f;   // ±500 °/s

uint8_t mpuAddr = 0;      // trouvé automatiquement (0x68 ou 0x69)
uint32_t nbLectures = 0;
uint32_t nbErreurs  = 0;

// ---------------------------------------------------------------------
bool ping(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

int readReg(uint8_t reg) {           // -1 si échec
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(mpuAddr, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

void scanI2C() {
  Serial.println("\n=== 1. SCAN DU BUS I2C ===");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (ping(a)) {
      Serial.printf("  Peripherique trouve a 0x%02X", a);
      if (a == 0x68 || a == 0x69) Serial.print("  <- MPU6050 probable");
      if (a == 0x08)              Serial.print("  <- ESP32 esclave");
      Serial.println();
      n++;
    }
  }
  if (n == 0) {
    Serial.println("  AUCUN peripherique !");
    Serial.println("  -> Verifier VCC (3.3V), GND, SDA=21, SCL=22 (pas inverses)");
    Serial.println("  -> Verifier les fils sur la breadboard");
    Serial.println("  -> Debrancher l'ESP32 esclave et refaire le test");
  }
}

// ---------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n\n##### DIAGNOSTIC MPU6050 #####");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(50);

  // 1. Scan
  scanI2C();

  // 2. Adresse du MPU
  Serial.println("\n=== 2. RECHERCHE DU MPU6050 ===");
  if (ping(0x68))      mpuAddr = 0x68;
  else if (ping(0x69)) mpuAddr = 0x69;

  if (mpuAddr == 0) {
    Serial.println("  ECHEC : rien a 0x68 ni 0x69.");
    Serial.println("  Le capteur ne repond pas : probleme de cablage ou d'alimentation.");
    Serial.println("  (Le diagnostic s'arrete ici. Corriger puis appuyer sur EN/RESET.)");
    while (true) delay(1000);
  }
  Serial.printf("  OK : MPU trouve a 0x%02X\n", mpuAddr);
  if (mpuAddr == 0x69)
    Serial.println("  ATTENTION : AD0 est a l'etat haut -> mettre MPU_ADDR = 0x69 dans votre code");

  // 3. WHO_AM_I
  Serial.println("\n=== 3. IDENTIFICATION (WHO_AM_I) ===");
  int id = readReg(0x75);
  if (id < 0) {
    Serial.println("  ECHEC de lecture : le bus est instable (faux contact, fils trop longs).");
  } else {
    Serial.printf("  WHO_AM_I = 0x%02X -> ", id);
    switch (id) {
      case 0x68: Serial.println("vrai MPU6050"); break;
      case 0x70: Serial.println("MPU6500 (clone compatible)"); break;
      case 0x71: Serial.println("MPU9250 (compatible)"); break;
      case 0x72: Serial.println("clone MPU6050 (compatible en general)"); break;
      case 0x98: Serial.println("clone (compatible en general)"); break;
      case 0x00: Serial.println("lecture vide -> probleme de cablage"); break;
      default:   Serial.println("inconnu, mais on essaie quand meme"); break;
    }
  }

  // 4. Réveil + configuration
  Serial.println("\n=== 4. REVEIL ET CONFIGURATION ===");
  bool ok = writeReg(0x6B, 0x00);   // sortie du mode veille
  delay(100);
  ok &= writeReg(0x1A, 0x03);       // filtre passe-bas ~44 Hz
  ok &= writeReg(0x1B, 0x08);       // gyro ±500 °/s
  ok &= writeReg(0x1C, 0x08);       // accel ±4 g
  int pwr = readReg(0x6B);
  Serial.printf("  Ecritures : %s\n", ok ? "OK" : "ECHEC");
  Serial.printf("  PWR_MGMT_1 = 0x%02X %s\n", pwr,
                (pwr & 0x40) ? "-> ENCORE EN VEILLE !" : "-> reveille");

  Serial.println("\n=== 5. LECTURE EN CONTINU (5 lignes/s) ===");
  Serial.println("  A plat et immobile : AccZ ~ 1000 mg, AccX/AccY ~ 0, |Acc| ~ 1000 mg");
  Serial.println("  Bougez le capteur : les valeurs doivent changer.\n");
}

// ---------------------------------------------------------------------
void loop() {
  int16_t raw[7];
  bool ok = false;

  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) == 0 &&
      Wire.requestFrom(mpuAddr, (uint8_t)14) == 14) {
    for (int i = 0; i < 7; i++) {
      int16_t hi = Wire.read();
      int16_t lo = Wire.read();
      raw[i] = (hi << 8) | lo;
    }
    ok = true;
  }

  nbLectures++;
  if (!ok) {
    nbErreurs++;
    Serial.printf("  ERREUR de lecture (%lu / %lu)\n", nbErreurs, nbLectures);
    delay(200);
    return;
  }

  float ax = 1000.0f * raw[0] / ACC_LSB_PER_G;
  float ay = 1000.0f * raw[1] / ACC_LSB_PER_G;
  float az = 1000.0f * raw[2] / ACC_LSB_PER_G;
  float tC = raw[3] / 340.0f + 36.53f;
  float gx = raw[4] / GYR_LSB_PER_DPS;
  float gy = raw[5] / GYR_LSB_PER_DPS;
  float gz = raw[6] / GYR_LSB_PER_DPS;
  float mag = sqrtf(ax * ax + ay * ay + az * az);

  Serial.printf("Acc(mg) X:%6.0f Y:%6.0f Z:%6.0f |Acc|:%5.0f  Gyro(dps) X:%6.1f Y:%6.1f Z:%6.1f  T:%4.1fC  err:%lu/%lu",
                ax, ay, az, mag, gx, gy, gz, tC, nbErreurs, nbLectures);

  // Verdict automatique
  if (raw[0] == 0 && raw[1] == 0 && raw[2] == 0)
    Serial.print("  <- TOUT A ZERO : capteur en veille ou mal lu");
  else if (raw[0] == -1 && raw[1] == -1 && raw[2] == -1)
    Serial.print("  <- TOUT A -1 : SDA/SCL flottants (fil debranche ?)");
  else if (mag < 700 || mag > 1300)
    Serial.print("  <- |Acc| loin de 1000 mg : capteur en mouvement, ou mauvaise echelle");
  else
    Serial.print("  <- OK");
  Serial.println();

  delay(200);
}