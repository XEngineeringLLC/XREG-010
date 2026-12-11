// XREG-010
// Copyright (C) 2026 X Engineering LLC
// Contact: joe@xengineering.net

// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, version 3 of the License.

// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

// You should have received a copy of the GNU General Public License
// along with this program. If not, see <https://www.gnu.org/licenses/>.

// Battery-temp source helpers (6_functions.ino)
bool tempProbeFresh(uint8_t idx);
const char *battTempSrcName(uint8_t src);
// Sensor-fault helpers (6_functions.ino); the auto prototypes miss these
bool fieldReasonIsFault(FieldEventReason r);
uint16_t sensorOverriddenBits();
const char *sensorFaultName(uint8_t bit);
void sensorFaultNames(uint16_t bits, char *out, size_t n);
const char *reasonToString(FieldEventReason r);
bool alarmBatteryVoltage(float &v);
static bool chargeDecisionExternalV(float &out);
// The owner's settings under demoEnter's forced ones (9_demo.ino)
bool demoRealIgnoreTemperature();
bool demoRealShunt();

void SystemTime(const tN2kMsg &N2kMsg) {
  unsigned char SID;
  uint16_t SystemDate;
  double SystemTime;
  tN2kTimeSource TimeSource;

  if (ParseN2kSystemTime(N2kMsg, SID, SystemDate, SystemTime, TimeSource)) {
    // Senders with no fix or an unset clock still transmit (NA, or a 1970/1980 date); stamping those
    // fresh would block phone and NTP time for as long as they keep coming.
    time_t t = (time_t)SystemDate * 86400 + (time_t)SystemTime;
    if (!N2kIsNA(SystemDate) && !N2kIsNA(SystemTime) && SystemTime >= 0.0 && SystemTime < 86401.0
        && t > 1577836800 && t < 4102444800LL) {   // 2020 .. 2100
      lastNmea2kSystemTimeMs = millis();  // freshness for priority chain (NMEA > Phone > NTP)
      syncTimeFromGPS(SystemDate, SystemTime);
    }

    if (NMEA2KVerbose) {
      OutputStream->println("System time:");
      PrintLabelValWithConversionCheckUnDef("  SID: ", SID, 0, true);
      PrintLabelValWithConversionCheckUnDef("  days since 1.1.1970: ", SystemDate, 0, true);
      PrintLabelValWithConversionCheckUnDef("  seconds since midnight: ", SystemTime, 0, true);
      OutputStream->print("  time source: ");
      PrintN2kEnumType(TimeSource, OutputStream);
    }
  } else {
    if (NMEA2KVerbose) {
      OutputStream->print("Failed to parse PGN: ");
      OutputStream->println(N2kMsg.PGN);
    }
  }
}

void Rudder(const tN2kMsg &N2kMsg) {
  unsigned char Instance;
  tN2kRudderDirectionOrder RudderDirectionOrder;
  double RudderPosition;
  double AngleOrder;

  if (ParseN2kRudder(N2kMsg, RudderPosition, Instance, RudderDirectionOrder, AngleOrder)) {
    //Uncomment below to get serial montior back
    // PrintLabelValWithConversionCheckUnDef("Rudder: ", Instance, 0, true);
    // PrintLabelValWithConversionCheckUnDef("  position (deg): ", RudderPosition, &RadToDeg, true);
    // OutputStream->print("  direction order: ");
    // PrintN2kEnumType(RudderDirectionOrder, OutputStream);
    // PrintLabelValWithConversionCheckUnDef("  angle order (deg): ", AngleOrder, &RadToDeg, true);
  } else {
    OutputStream->print("Failed to parse PGN: ");
    OutputStream->println(N2kMsg.PGN);
  }
}
// §10.8: a field is usable only when available AND plausible. N2kIsNA catches 0xFFFF alone; 0xFFFE and
// the other reserved codes decode as real numbers (0xFFFE battery temp ~720 °F, SOG ~1273 kn).
static inline bool n2kIn(double v, double lo, double hi) {
  return !N2kIsNA(v) && !isnan(v) && v >= lo && v <= hi;
}
static const double N2K_TWO_PI = 6.2832;
//*****************************************************************************
void Heading(const tN2kMsg &N2kMsg) {
  static unsigned long lastHeadingUpdate = 0;
  if (millis() - lastHeadingUpdate < 2000) return;
  unsigned char SID;
  tN2kHeadingReference HeadingReference;
  double Heading;
  double Deviation;
  double Variation;

  if (ParseN2kHeading(N2kMsg, SID, Heading, Deviation, Variation, HeadingReference)) {
    if (!n2kIn(Heading, 0.0, N2K_TWO_PI)) return;        // F-RES-04: skip NA / reserved field, otherwise -1e9 leaks into HeadingNMEA
    lastHeadingUpdate = millis();   // stamped only once accepted: an NA frame from another sender must not take the slot
    HeadingNMEA = Heading * 180.0 / PI;
    HeadingRefNMEA = (HeadingReference == N2khr_true) ? 0
                   : (HeadingReference == N2khr_magnetic) ? 1 : -1;
    HeadingVariationDeg = n2kIn(Variation, -PI, PI) ? (float)(Variation * 180.0 / PI) : NAN;
    MARK_FRESH(IDX_HEADING_NMEA);

    // Uncomment below to get serial monitor output back
    // OutputStream->println("Heading:");
    // PrintLabelValWithConversionCheckUnDef("  SID: ", SID, 0, true);
    // OutputStream->print("  reference: ");
    // PrintN2kEnumType(HeadingReference, OutputStream);
    // PrintLabelValWithConversionCheckUnDef("  Heading (deg): ", Heading, &RadToDeg, true);
    // PrintLabelValWithConversionCheckUnDef("  Deviation (deg): ", Deviation, &RadToDeg, true);
    // PrintLabelValWithConversionCheckUnDef("  Variation (deg): ", Variation, &RadToDeg, true);
  } else {
    OutputStream->print("Failed to parse PGN: ");
    OutputStream->println(N2kMsg.PGN);
  }
}
//*****************************************************************************
// Best 60 s time-weighted mean SOG (Sustained Speed record). Integrated from timestamped samples so it
// is cadence-independent; a score needs a fully covered 60 s with no gap past SUST_MAX_GAP_MS, so an
// NMEA dropout cannot manufacture a record from two samples far apart.
static uint8_t sustHead = 0, sustCount = 0;   // file scope for sustainedSpeedReset()
void updateSustainedSpeed(float sogKn) {
  uint8_t &head = sustHead, &count = sustCount;
  if (!sustT || !sustV) return;   // PSRAM ring (allocated in setup)
  uint32_t *t = sustT;
  float    *v = sustV;

  const uint32_t now = millis();
  const uint8_t newest = (uint8_t)((head + SUST_RING_SIZE - 1) % SUST_RING_SIZE);

  if (count) {
    if (now < t[newest]) count = 0;                          // millis() rollover
    else if (now - t[newest] < SUST_STORE_MIN_MS) return;    // decimate to 1 Hz
    else if (now - t[newest] > SUST_MAX_GAP_MS) count = 0;   // dropout — window starts over
  }

  t[head] = now;
  v[head] = sogKn;
  head = (uint8_t)((head + 1) % SUST_RING_SIZE);
  if (count < SUST_RING_SIZE) count++;

  sogSust1m = 0.0f;
  if (count < 2) return;

  // Newest → oldest, step-hold: each sample's value held until the next one arrived.
  double area = 0.0;   // kn·ms
  uint32_t span = 0;
  bool covered = false;
  for (uint8_t k = 1; k < count; k++) {
    const uint8_t newerIdx = (uint8_t)((head + SUST_RING_SIZE - k) % SUST_RING_SIZE);
    const uint8_t olderIdx = (uint8_t)((head + SUST_RING_SIZE - k - 1) % SUST_RING_SIZE);
    uint32_t dt = t[newerIdx] - t[olderIdx];
    if (dt == 0) continue;
    if (dt > SUST_MAX_GAP_MS) break;
    if (span + dt >= SUST_WINDOW_MS) { dt = SUST_WINDOW_MS - span; covered = true; }
    area += (double)v[olderIdx] * dt;
    span += dt;
    if (covered) break;
  }
  if (!covered || span == 0) return;

  sogSust1m = (float)(area / span);
  if (sogSust1m > MaxSpeed) MaxSpeed = sogSust1m;
  if (sogSust1m > MaxSpeed_AllTime) MaxSpeed_AllTime = sogSust1m;
}
// Starts the window over: demo exit, whose last simulated sample is inside SUST_MAX_GAP_MS of the first real one.
void sustainedSpeedReset() {
  sustCount = 0;
  sogSust1m = 0.0f;
}

//*****************************************************************************
void COGSOG(const tN2kMsg &N2kMsg) {
  static unsigned long lastCOGSOGUpdate = 0;
  if (millis() - lastCOGSOGUpdate < 2000) return;

  unsigned char SID;
  tN2kHeadingReference HeadingReference;
  double COG;
  double SOG;

  if (ParseN2kCOGSOGRapid(N2kMsg, SID, HeadingReference, COG, SOG)) {
    // F-RES-04: bail entirely if both fields NA; otherwise update each independently.
    const bool cogOk = n2kIn(COG, 0.0, N2K_TWO_PI);
    const bool sogOk = n2kIn(SOG, 0.0, 30.9);   // 60 kn
    if (!cogOk && !sogOk) return;
    lastCOGSOGUpdate = millis();   // stamped only once a field is accepted: an all-NA frame from another sender must not take the slot
    // Phone GPS selected: NMEA values are not written (freshness stamps still land, for /debug) so
    // the record chain and leaderboard flag never mix sources.
    if (cogOk) {
      lastNmea2kCogMs = millis();
      if (speedSourceMode != SPD_SRC_PHONE) {
        COGNMEA = COG * 180.0 / PI;
        MARK_FRESH(IDX_COG_NMEA);
      }
    }
    if (sogOk) {
      lastNmea2kSogMs = millis();
      if (speedSourceMode != SPD_SRC_PHONE) {
        SOGNMEA = SOG * 1.94384;     // m/s → knots
        MARK_FRESH(IDX_SOG_NMEA);

        updateSustainedSpeed(SOGNMEA);
        wmIgnUpdate(wmIgn_SOG, SOGNMEA);  // ignition-cycle watermark
      }
    }

  } else {
    OutputStream->print("Failed to parse PGN: ");
    OutputStream->println(N2kMsg.PGN);
  }
}

//*****************************************************************************

void GNSS(const tN2kMsg &N2kMsg) {
  //Serial.println("=== GNSS function called ===");
  //Serial.printf("PGN: %lu\n", N2kMsg.PGN);
  static unsigned long lastGNSSUpdate = 0;
  if (millis() - lastGNSSUpdate < 2000) return;

  unsigned char SID;
  uint16_t DaysSince1970;
  double SecondsSinceMidnight;
  double Latitude;
  double Longitude;
  double Altitude;
  tN2kGNSStype GNSStype;
  tN2kGNSSmethod GNSSmethod;
  unsigned char nSatellites;
  double HDOP;
  double PDOP;
  double GeoidalSeparation;
  unsigned char nReferenceStations;
  tN2kGNSStype ReferenceStationType;
  uint16_t ReferenceStationID;
  double AgeOfCorrection;

  if (ParseN2kGNSS(N2kMsg, SID, DaysSince1970, SecondsSinceMidnight,
                   Latitude, Longitude, Altitude,
                   GNSStype, GNSSmethod,
                   nSatellites, HDOP, PDOP, GeoidalSeparation,
                   nReferenceStations, ReferenceStationType, ReferenceStationID,
                   AgeOfCorrection)) {

    //Serial.println("GNSS parsing SUCCESS!");
    //Serial.printf("Raw values - Lat: %f, Lon: %f, Sats: %d\n", Latitude, Longitude, nSatellites);

    if (!isnan(Latitude) && !isnan(Longitude) && Latitude != 0.0 && Longitude != 0.0 && abs(Latitude) <= 90.0 && abs(Longitude) <= 180.0 && nSatellites > 0) {

      lastGNSSUpdate = millis();   // stamped only on a usable fix: a no-fix frame from another sender must not take the slot
      LatitudeNMEA = Latitude;
      LongitudeNMEA = Longitude;
      SatelliteCountNMEA = (nSatellites == 0xFF) ? 0 : nSatellites;   // 0xFF is the N2K "not available" code, not 255 satellites
      lastNmea2kGnssMs = millis();  // freshness for GPS priority chain (NMEA > Phone)
      currentGpsSource = GPS_NMEA;  // NMEA wins when present; consumePhoneGps() flips this when NMEA goes stale

      MARK_FRESH(IDX_LATITUDE_NMEA);
      MARK_FRESH(IDX_LONGITUDE_NMEA);
      MARK_FRESH(IDX_SATELLITE_COUNT);

      //Serial.printf("Valid GNSS data stored - LatNMEA: %f, LonNMEA: %f, SatNMEA: %d\n", LatitudeNMEA, LongitudeNMEA, SatelliteCountNMEA);
    } else {
      //Serial.println("GNSS data invalid - values are NaN, zero, or out of range");
    }
  } else {
    //Serial.println("GNSS parsing FAILED!");
  }
}
//*****************************************************************************
void GNSSSatsInView(const tN2kMsg &N2kMsg) {
  unsigned char SID;
  tN2kRangeResidualMode Mode;
  uint8_t NumberOfSVs;
  tSatelliteInfo SatelliteInfo;

  if (ParseN2kPGNSatellitesInView(N2kMsg, SID, Mode, NumberOfSVs)) {

    if (NMEA2KVerbose) {
      OutputStream->println("Satellites in view: ");
      OutputStream->print("  mode: ");
      OutputStream->println(Mode);
      OutputStream->print("  number of satellites: ");
      OutputStream->println(NumberOfSVs);
      for (uint8_t i = 0; i < NumberOfSVs && ParseN2kPGNSatellitesInView(N2kMsg, i, SatelliteInfo); i++) {
        OutputStream->print("  Satellite PRN: ");
        OutputStream->println(SatelliteInfo.PRN);
        PrintLabelValWithConversionCheckUnDef("    elevation: ", SatelliteInfo.Elevation, &RadToDeg, true, 1);
        PrintLabelValWithConversionCheckUnDef("    azimuth:   ", SatelliteInfo.Azimuth, &RadToDeg, true, 1);
        PrintLabelValWithConversionCheckUnDef("    SNR:       ", SatelliteInfo.SNR, 0, true, 1);
        PrintLabelValWithConversionCheckUnDef("    residuals: ", SatelliteInfo.RangeResiduals, 0, true, 1);
        OutputStream->print("    status: ");
        OutputStream->println(SatelliteInfo.UsageStatus);
      }
    }
  }
}
//*****************************************************************************
void BatteryConfigurationStatus(const tN2kMsg &N2kMsg) {
  unsigned char BatInstance;
  tN2kBatType BatType;
  tN2kBatEqSupport SupportsEqual;
  tN2kBatNomVolt BatNominalVoltage;
  tN2kBatChem BatChemistry;
  double BatCapacity;
  int8_t BatTemperatureCoefficient;
  double PeukertExponent;
  int8_t ChargeEfficiencyFactor;

  if (NMEA2KVerbose != 1) return;  // display-only handler; prints would flood the console at bus rate
  if (ParseN2kBatConf(N2kMsg, BatInstance, BatType, SupportsEqual, BatNominalVoltage, BatChemistry, BatCapacity, BatTemperatureCoefficient, PeukertExponent, ChargeEfficiencyFactor)) {
    PrintLabelValWithConversionCheckUnDef("Battery instance: ", BatInstance, 0, true);
    OutputStream->print("  - type: ");
    PrintN2kEnumType(BatType, OutputStream);
    OutputStream->print("  - support equal.: ");
    PrintN2kEnumType(SupportsEqual, OutputStream);
    OutputStream->print("  - nominal voltage: ");
    PrintN2kEnumType(BatNominalVoltage, OutputStream);
    OutputStream->print("  - chemistry: ");
    PrintN2kEnumType(BatChemistry, OutputStream);
    PrintLabelValWithConversionCheckUnDef("  - capacity (Ah): ", BatCapacity, &CoulombToAh, true);
    PrintLabelValWithConversionCheckUnDef("  - temperature coefficient (%): ", BatTemperatureCoefficient, 0, true);
    PrintLabelValWithConversionCheckUnDef("  - peukert exponent: ", PeukertExponent, 0, true);
    PrintLabelValWithConversionCheckUnDef("  - charge efficiency factor (%): ", ChargeEfficiencyFactor, 0, true);
  } else {
    OutputStream->print("Failed to parse PGN: ");
    OutputStream->println(N2kMsg.PGN);
  }
}
//*****************************************************************************
// The battery-receive source lock (n2kRxBattSrc, n2kRxSocSrc): the locked sender, or any sender once it has been silent.
static uint32_t n2kRxBattSrcMs = 0, n2kRxSocSrcMs = 0;
static bool n2kRxSrcAccept(uint8_t src, uint8_t &lockSrc, uint32_t &lockMs) {
  const uint32_t now = millis();
  if (lockSrc != 255 && src != lockSrc && now - lockMs <= N2K_RX_SRC_LOCK_MS) return false;
  lockSrc = src;
  lockMs = now;
  return true;
}
void DCStatus(const tN2kMsg &N2kMsg) {
  unsigned char SID;
  unsigned char DCInstance;
  tN2kDCType DCType;
  unsigned char StateOfCharge;
  unsigned char StateOfHealth;
  double TimeRemaining;
  double RippleVoltage;
  double Capacity;

  if (!ParseN2kDCStatus(N2kMsg, SID, DCInstance, DCType, StateOfCharge, StateOfHealth, TimeRemaining, RippleVoltage, Capacity)) {
    if (NMEA2KVerbose == 1) {
      OutputStream->print("Failed to parse PGN: ");
      OutputStream->println(N2kMsg.PGN);
    }
    return;
  }
  // Ingest SOC/SOH from the selected battery bank (display/telemetry only, never control). One sender (n2kRxSocSrc); a
  // field it leaves not-available keeps its last value for N2K_RX_SRC_LOCK_MS rather than blanking it.
  if (DCInstance == n2kRxBattInstance && DCType == N2kDCt_Battery && n2kRxSrcAccept(N2kMsg.Source, n2kRxSocSrc, n2kRxSocSrcMs)) {
    static uint32_t socMs = 0, sohMs = 0;
    const uint32_t now = millis();
    if (StateOfCharge <= 100) { n2kRxSoc = (int)StateOfCharge; socMs = now; }   // >100 = N2K not-available encoding
    else if (now - socMs > N2K_RX_SRC_LOCK_MS) n2kRxSoc = -1;
    if (StateOfHealth <= 100) { n2kRxSoh = (int)StateOfHealth; sohMs = now; }
    else if (now - sohMs > N2K_RX_SRC_LOCK_MS) n2kRxSoh = -1;
    if (StateOfCharge <= 100 || StateOfHealth <= 100) MARK_FRESH(IDX_N2K_SOC);
  }
  if (NMEA2KVerbose == 1) {
    OutputStream->print("DC instance: ");
    OutputStream->println(DCInstance);
    OutputStream->print("  - type: ");
    PrintN2kEnumType(DCType, OutputStream);
    OutputStream->print("  - state of charge (%): ");
    OutputStream->println(StateOfCharge);
    OutputStream->print("  - state of health (%): ");
    OutputStream->println(StateOfHealth);
    OutputStream->print("  - time remaining (h): ");
    OutputStream->println(TimeRemaining / 60);
    OutputStream->print("  - ripple voltage: ");
    OutputStream->println(RippleVoltage);
    OutputStream->print("  - capacity: ");
    OutputStream->println(Capacity);
  }
}
//*****************************************************************************
void BatteryStatus(const tN2kMsg &N2kMsg) {
  unsigned char SID;
  unsigned char BatteryInstance;
  double BatteryVoltage;
  double BatteryCurrent;
  double BatteryTemperature;

  if (!ParseN2kDCBatStatus(N2kMsg, BatteryInstance, BatteryVoltage, BatteryCurrent, BatteryTemperature, SID)) {
    if (NMEA2KVerbose == 1) {
      OutputStream->print("Failed to parse PGN: ");
      OutputStream->println(N2kMsg.PGN);
    }
    return;
  }
  // Selected bank (shunt or BMS "virtual shunt" on N2K): V/A are display only; T is batteryTempF()
  // source 2 (charge lockouts, CV derate). One sender (n2kRxBattSrc). IDX_N2K_BATT stamps the frame, not each field, so a
  // field the sender leaves out keeps its last value only for N2K_RX_SRC_LOCK_MS, then reads NAN.
  static uint32_t vMs = 0, aMs = 0, tMs = 0;
  const uint32_t now = millis();
  const bool vOk = n2kIn(BatteryVoltage, 0.0, 70.0 * ((double)SYSTEM_VOLTAGE_CLASS / 12.0));
  const bool aOk = n2kIn(BatteryCurrent, -2000.0, 2000.0);
  const bool tOk = n2kIn(BatteryTemperature, 233.15, 358.15);   // -40..85 °C
  // A sender with a temperature takes the lock from one that has sent none for N2K_RX_SRC_LOCK_MS. Between two that both
  // send one, the holder keeps it.
  if (BatteryInstance == n2kRxBattInstance && tOk && n2kRxBattSrc != 255 && N2kMsg.Source != n2kRxBattSrc
      && now - tMs > N2K_RX_SRC_LOCK_MS)
    n2kRxBattSrc = 255;
  if (BatteryInstance == n2kRxBattInstance && n2kRxSrcAccept(N2kMsg.Source, n2kRxBattSrc, n2kRxBattSrcMs)) {
    if (vOk) { n2kRxBattV = (float)BatteryVoltage; vMs = now; }
    else if (now - vMs > N2K_RX_SRC_LOCK_MS) n2kRxBattV = NAN;
    if (aOk) { n2kRxBattA = (float)BatteryCurrent; aMs = now; }
    else if (now - aMs > N2K_RX_SRC_LOCK_MS) n2kRxBattA = NAN;
    if (tOk) { n2kRxBattTempF = (float)KelvinToF(BatteryTemperature); tMs = now; }
    else if (now - tMs > N2K_RX_SRC_LOCK_MS) n2kRxBattTempF = NAN;
    if (vOk || aOk || tOk) MARK_FRESH(IDX_N2K_BATT);
  }
  if (NMEA2KVerbose == 1) {
    OutputStream->print("Battery instance: ");
    OutputStream->println(BatteryInstance);
    PrintLabelValWithConversionCheckUnDef("  - voltage (V): ", BatteryVoltage, 0, true);
    PrintLabelValWithConversionCheckUnDef("  - current (A): ", BatteryCurrent, 0, true);
    PrintLabelValWithConversionCheckUnDef("  - temperature (C): ", BatteryTemperature, &KelvinToC, true);
  }
}
//*****************************************************************************
void Speed(const tN2kMsg &N2kMsg) {
  unsigned char SID;
  double SOW;
  double SOG;
  tN2kSpeedWaterReferenceType SWRT;

  if (ParseN2kBoatSpeed(N2kMsg, SID, SOW, SOG, SWRT)) {
    // STW feeds the performance polar (removes current); SOG comes from the COG/SOG rapid PGN.
    if (n2kIn(SOW, 0.0, 30.9)) {   // 60 kn
      STWNMEA = SOW * 1.94384;      // m/s → knots
      MARK_FRESH(IDX_STW_NMEA);
    }
    if (NMEA2KVerbose == 1) {
      OutputStream->print("Boat speed:");
      PrintLabelValWithConversionCheckUnDef(" SOW:", N2kIsNA(SOW) ? SOW : msToKnots(SOW));
      PrintLabelValWithConversionCheckUnDef(", SOG:", N2kIsNA(SOG) ? SOG : msToKnots(SOG));
      OutputStream->print(", ");
      PrintN2kEnumType(SWRT, OutputStream, true);
    }
  }
}
// Stamped only by a true-wind PGN: IDX_TRUE_WIND_SPEED can't tell upstream from derived (the
// derivation stamps it too).
static volatile uint32_t trueWindUpstreamMs = 0;

void WindSpeed(const tN2kMsg &N2kMsg) {
  // Apparent and true arrive as separate 130306 messages: each kind has its own 2 s throttle, checked after the reference decode, so neither starves the other.
  static unsigned long lastApparentWindMs = 0;
  static unsigned long lastTrueWindMs = 0;

  unsigned char SID;
  double WindSpeed;
  double WindAngle;
  tN2kWindReference WindReference;

  if (ParseN2kWindSpeed(N2kMsg, SID, WindSpeed, WindAngle, WindReference)) {
    // F-RES-04: an out-of-window field (0xFFFE and friends) is treated exactly like NA.
    if (!n2kIn(WindSpeed, 0.0, 77.2)) WindSpeed = N2kDoubleNA;   // 150 kn
    if (!n2kIn(WindAngle, 0.0, N2K_TWO_PI)) WindAngle = N2kDoubleNA;
    if (N2kIsNA(WindSpeed) && N2kIsNA(WindAngle)) return;

    // PGN 130306 carries apparent OR true wind; true values must never land in the apparent globals
    // (calculateDerivedMetrics would convert them again). True_North/Magnetic are earth-frame TWD,
    // True_boat/True_water already boat-relative.
    bool isTrue = (WindReference == N2kWind_True_North ||
                   WindReference == N2kWind_Magnetic ||
                   WindReference == N2kWind_True_boat ||
                   WindReference == N2kWind_True_water);

    unsigned long &lastKindMs = isTrue ? lastTrueWindMs : lastApparentWindMs;
    if (millis() - lastKindMs < 2000) return;
    lastKindMs = millis();

    if (isTrue) {
      if (!N2kIsNA(WindSpeed)) {
        TrueWindSpeedNMEA = WindSpeed * 1.94384;
        MARK_FRESH(IDX_TRUE_WIND_SPEED);
        trueWindUpstreamMs = millis() ? millis() : 1;
      }
      if (!N2kIsNA(WindAngle)) {
        float angDeg = WindAngle * 180.0 / PI;
        while (angDeg < 0)       angDeg += 360.0;
        while (angDeg >= 360.0)  angDeg -= 360.0;
        if ((WindReference == N2kWind_True_North || WindReference == N2kWind_Magnetic) &&
            !IS_STALE(IDX_HEADING_NMEA)) {
          // TWD - heading is valid only in a shared reference; on a mismatch shift heading by the
          // 127250 variation (true = magnetic + east-positive variation). Unknown ref or no variation: raw subtract.
          float headingForFrame = HeadingNMEA;
          if (!isnan(HeadingVariationDeg) && HeadingRefNMEA >= 0) {
            bool windIsTrueNorth = (WindReference == N2kWind_True_North);
            bool headingIsMagnetic = (HeadingRefNMEA == 1);
            if (windIsTrueNorth && headingIsMagnetic)        headingForFrame = HeadingNMEA + HeadingVariationDeg;
            else if (!windIsTrueNorth && !headingIsMagnetic) headingForFrame = HeadingNMEA - HeadingVariationDeg;
          }
          float twa = angDeg - headingForFrame;
          while (twa < 0)        twa += 360.0;
          while (twa >= 360.0)   twa -= 360.0;
          TrueWindAngleNMEA = twa;
        } else {
          // Already boat-relative, or earth-frame with no heading (Zambretti adds heading back in JS)
          TrueWindAngleNMEA = angDeg;
        }
        MARK_FRESH(IDX_TRUE_WIND_ANGLE);
      }
      if (!N2kIsNA(WindSpeed)) UpdateWindMaximums();
    } else {
      // Apparent (N2kWind_Apparent or unknown reference)
      if (!N2kIsNA(WindSpeed)) {
        ApparentWindSpeedNMEA = WindSpeed * 1.94384;
        MARK_FRESH(IDX_APPARENT_WIND_SPEED);
      }
      if (!N2kIsNA(WindAngle)) {
        ApparentWindAngleNMEA = WindAngle * 180.0 / PI;
        MARK_FRESH(IDX_APPARENT_WIND_ANGLE);
      }
      if (!N2kIsNA(WindSpeed)) UpdateWindMaximums();  // also guards TrueWindSpeedNMEA internally
    }

  } else {
    OutputStream->print("Failed to parse PGN: ");
    OutputStream->println(N2kMsg.PGN);
  }
}
//*****************************************************************************
void WaterDepth(const tN2kMsg &N2kMsg) {
  unsigned char SID;
  double DepthBelowTransducer;
  double Offset;

  if (ParseN2kWaterDepth(N2kMsg, SID, DepthBelowTransducer, Offset)) {
    // Offset > 0 = depth below waterline, < 0 = below keel; either way the sum is stored as depth.
    if (n2kIn(DepthBelowTransducer, 0.0, 2000.0)) {
      double effectiveDepth_m = DepthBelowTransducer + (n2kIn(Offset, -100.0, 100.0) ? Offset : 0.0);
      if (effectiveDepth_m >= 0) {
        WaterDepth_m = (float)effectiveDepth_m;
        MARK_FRESH(IDX_WATER_DEPTH);
      }
    }
    if (NMEA2KVerbose == 1) {
      if (N2kIsNA(Offset) || Offset == 0) {
        PrintLabelValWithConversionCheckUnDef("Depth below transducer", DepthBelowTransducer);
        if (N2kIsNA(Offset)) {
          OutputStream->println(", offset not available");
        } else {
          OutputStream->println(", offset=0");
        }
      } else {
        if (Offset > 0) {
          OutputStream->print("Water depth:");
        } else {
          OutputStream->print("Depth below keel:");
        }
        if (!N2kIsNA(DepthBelowTransducer)) {
          OutputStream->println(DepthBelowTransducer + Offset);
        } else {
          OutputStream->println(" not available");
        }
      }
    }
  }
}
//*****************************************************************************
void Attitude(const tN2kMsg &N2kMsg) {
  unsigned char SID;
  double Yaw;
  double Pitch;
  double Roll;

  if (NMEA2KVerbose != 1) return;  // display-only handler; PGN 127257 arrives at 10 Hz from common compasses
  if (ParseN2kAttitude(N2kMsg, SID, Yaw, Pitch, Roll)) {
    OutputStream->println("Attitude:");
    PrintLabelValWithConversionCheckUnDef("  SID: ", SID, 0, true);
    PrintLabelValWithConversionCheckUnDef("  Yaw (deg): ", Yaw, &RadToDeg, true);
    PrintLabelValWithConversionCheckUnDef("  Pitch (deg): ", Pitch, &RadToDeg, true);
    PrintLabelValWithConversionCheckUnDef("  Roll (deg): ", Roll, &RadToDeg, true);
  } else {
    OutputStream->print("Failed to parse PGN: ");
    OutputStream->println(N2kMsg.PGN);
  }
}
void HandleNMEA2000Msg(const tN2kMsg &N2kMsg) {
  // VREG carrier: handled ahead of the receive gate (DVCC has its own switch) and only by its own decoder.
  // Gate matches dvccRawFrameTap's (NMEA2KData || dvccEn): the UI asks the user to verify decoded CVL/CCL
  // against the GX BEFORE enabling follow. Decode only; the clamps stay gated on dvccEn.
  if (N2kMsg.PGN == 126720UL) {
    if ((dvccEn == 1 || NMEA2KData == 1) && dvccSrcType == 0) VictronVreg126720(N2kMsg);
    return;
  }
  // Bus identity (spec §15): 60928 NAME + 126996 product info, ungated so the roster fills whenever
  // ParseMessages runs (a transmit-only node still lists the bus, §16.2). Passive; these fall through to the normal path.
  if (N2kMsg.PGN == 60928UL) {
    dvccNoteName((uint8_t)N2kMsg.Source, N2kMsg.Data, N2kMsg.DataLen);
  } else if (N2kMsg.PGN == 126996UL) {
    dvccNoteProductInfo(N2kMsg);
  }
  // Receive off: ParseMessages may still run to service the transmit node (address claim, heartbeat),
  // so bus data is dropped here.
  if (NMEA2KData != 1) return;
  int iHandler;
  if (NMEA2KVerbose == 1) {
    OutputStream->print("In Main Handler: ");
    OutputStream->println(N2kMsg.PGN);
  }
  for (iHandler = 0; NMEA2000Handlers[iHandler].PGN != 0 && !(N2kMsg.PGN == NMEA2000Handlers[iHandler].PGN); iHandler++)
    ;

  if (NMEA2000Handlers[iHandler].PGN != 0) {
    NMEA2000Handlers[iHandler].Handler(N2kMsg);
  }
}

// ===== DVCC-style charge-limit follow (CVL/CCL) — spec: Working Markdown Docs/DVCC_FOLLOW_SPEC.md =====
// Decode here: arithmetic only, no allocation/I/O/flash. dvccTick (1 Hz) runs the trust machine and
// publishes dvccCvlV / dvccCclA, consumed in AdjustFieldLearnMode.

// Trust-machine constants (protection-adjacent, owner-approved values)
#define DVCC_CCL_MAX_A 1500.0f     // charge-current limit above this (or negative) = implausible → UNTRUSTED
#define DVCC_FLAP_DELTA_V 1.0f     // per-12V-class CVL jump between consecutive updates that counts as a flap
#define DVCC_FLAP_COUNT 5          // more than this many flaps inside the window → UNTRUSTED
#define DVCC_FLAP_WINDOW_MS 60000UL
#define DVCC_SETTLE_MIN_FRAMES 2   // RV-C broadcasts every 5 s, so settling is time-based plus this frame floor
#define DVCC_HANDOFF_SILENCE_MS 10000UL  // a rival sender is accepted after the current authority is silent this long

// dvccState values
#define DVCC_OFF 0
#define DVCC_WAITING 1
#define DVCC_SETTLING 2
#define DVCC_FOLLOWING 3
#define DVCC_STALE 4
#define DVCC_UNTRUSTED 5

static float dvccUntrustVal = 0.0f;    // the offending value, for the UI message

// Flap detection runs at ingest (per decoded update): a 1 Hz tick would alias fast flapping to steady.
// Ingest and tick both run on the loop task, so no locking.
static float dvccFlapLastCvl = NAN;
static uint32_t dvccFlapWindowStartMs = 0;
static uint8_t dvccFlapCount = 0;
static bool dvccFlapLatch = false;  // set by ingest, converted to UNTRUSTED by dvccTick
static float dvccFlapVal = 0.0f;

// Victron VREG registers arrive ONE FIELD PER FRAME (0x2001 voltage, 0x2015 current, 0x2108 allowed-to-charge), so the
// last-seen value of each is held per sending address and re-ingested together. A GX and a Lynx Smart BMS can both send
// them, and the GX's value is never above the battery's, so the lowest fresh value of each register is followed.
#define DVCC_VIC_SND_N 4
struct DvccVicSnd {
  bool used;
  uint8_t addr;
  float cvl, ccl;  // ccl = a broadcast 0x2015, battery current
  bool cut;        // 0x2108 said do-not-charge → effective CCL forced to 0
  // Last decode time of each held register: a register that stops arriving while others keep flowing must not hold forever.
  uint32_t cvlMs, cclMs, cutMs, lastMs;
};
static DvccVicSnd dvccVicSnd[DVCC_VIC_SND_N];
static uint32_t dvccVicCanMs = 0;      // last accepted register from any sender: the VE.Can carrier's own silence clock (0 = silent)
static uint8_t dvccVicLastAddr = 255;  // sender of that register, named as the authority when no value picks one
// 0x2015 addressed to this node: the GX's current share for this alternator (alternator basis) in the DVCC current handshake
// (spec §20). It lapses 60 s after the last one, and the broadcast limits rule again.
#define DVCC_VIC_SHARE_MS 60000UL
static float dvccVicShare = NAN;
static uint32_t dvccVicShareMs = 0;

// VREG frames owed to the bus (spec §20): queued by the receive tap, sent by nmea2kTransmitTick one per pass.
struct DvccVicNack {
  uint8_t dest;
  uint16_t reg, code;
};
static DvccVicNack dvccVicNackQ[4];
static uint8_t dvccVicNackN = 0;
static bool dvccVicNackLost = false;   // a refusal did not fit the queue: the broadcast 0x8500 is owed instead
static uint16_t dvccVicNackLostReg = 0;
static bool dvccVicCapDue = false;     // 0xEDF0 capacity broadcast owed: a request, a change, an address claim, or follow coming on
static bool dvccVicCapGoneDue = false; // 0xEDF0 = 0xFFFF owed: follow went off, so the GX drops DVCC at once (vecan-dbus asks only once)
static uint16_t dvccVicCapSent = 0;    // raw value of the last 0xEDF0 sent
static bool dvccVicEchoDue = false;    // 0x2015 echo owed: the share received, broadcast back as the value regulated to
static uint8_t dvccVicEchoVal[4];
static bool dvccVicShareGone = false;  // 0x2015 = 0xFFFF owed: the share lapsed or is no longer followed

static void dvccVicClearSenders() {
  for (uint8_t i = 0; i < DVCC_VIC_SND_N; i++) dvccVicSnd[i].used = false;
}

// A stale sender, flap history or held carrier value must never carry into judging a fresh authority.
static void dvccClearDecodeState() {
  dvccFlapLastCvl = NAN;
  dvccFlapWindowStartMs = 0;
  dvccFlapCount = 0;
  dvccFlapLatch = false;
  dvccVicClearSenders();
  dvccVicLastAddr = 255;
  dvccVicCanMs = 0;
  if (!isnan(dvccVicShare)) dvccVicShareGone = true;
  dvccVicShare = NAN;
  dvccRxCanCvl = dvccRxCanCcl = dvccRxCanShare = NAN;
  dvccRxWifiCvl = dvccRxWifiCcl = NAN;
  dvccRxWifiMs = 0;
}

void initDvccCapture() {
  dvccCapRing = (DvccCapEntry *)ps_malloc(sizeof(DvccCapEntry) * DVCC_CAP_N);
  if (!dvccCapRing) queueConsoleMessage("DVCC: capture ring PSRAM alloc failed (diagnostics only - follow unaffected)");
  dvccNodes = (DvccNode *)ps_malloc(sizeof(DvccNode) * DVCC_NODE_N);
  if (dvccNodes) memset(dvccNodes, 0, sizeof(DvccNode) * DVCC_NODE_N);
  else queueConsoleMessage("DVCC: node roster PSRAM alloc failed (capture loses sender identity - follow unaffected)");
}

// Inputs are untrusted (126996 strings, owner-typed battery make/model) and the capture is
// line-oriented, so a newline or control character would forge header lines.
void dvccCopyPlainText(char *dst, size_t dstSz, const char *src) {
  size_t n = 0;
  for (; src[n] != 0 && n + 1 < dstSz; n++) {
    char c = src[n];
    dst[n] = (c >= 32 && c <= 126) ? c : '?';
  }
  while (n > 0 && dst[n - 1] == ' ') n--;
  dst[n] = 0;
}

// Callers hold dvccCapMux. Returns an index, not DvccNode*: the Arduino-generated prototype lands
// above the struct definition in Xregulator.ino and would not compile.
static int dvccNodeSlot(uint8_t addr) {
  if (!dvccNodes) return -1;
  for (uint8_t i = 0; i < dvccNodeCount; i++)
    if (dvccNodes[i].addr == addr) return (int)i;
  uint8_t k;
  if (dvccNodeCount < DVCC_NODE_N) {
    k = dvccNodeCount++;
  } else {
    k = 0;
    for (uint8_t i = 1; i < DVCC_NODE_N; i++)
      if ((int32_t)(dvccNodes[i].lastMs - dvccNodes[k].lastMs) < 0) k = i;
  }
  memset(&dvccNodes[k], 0, sizeof(DvccNode));
  dvccNodes[k].addr = addr;
  return (int)k;
}

// PGN 60928 ISO Address Claim. The 8 NAME bytes, little-endian:
//   [0..3] u32: bits 0-20 unique number, bits 21-31 manufacturer code
//   [4] device instance (lower 3 bits | upper 5 bits)   [5] device function
//   [6] bit 0 reserved, bits 1-7 device class
//   [7] bit 7 arbitrary-address-capable, bits 4-6 industry group, bits 0-3 system instance
void dvccNoteName(uint8_t src, const unsigned char *d, int len) {
  if (!dvccNodes || len < 8) return;
  uint32_t lo = (uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
  uint32_t now = millis();
  portENTER_CRITICAL(&dvccCapMux);
  int k = dvccNodeSlot(src);
  if (k >= 0) {
    // A new NAME on this address is a different node: drop the previous occupant's 126996 strings so
    // the capture does not misname it.
    if (dvccNodes[k].haveName && (dvccNodes[k].unique != (lo & 0x1FFFFFUL) || dvccNodes[k].mfg != (uint16_t)(lo >> 21))) {
      dvccNodes[k].prodCode = 0;
      dvccNodes[k].vicProdId = 0;
      dvccNodes[k].model[0] = dvccNodes[k].sw[0] = dvccNodes[k].serial[0] = 0;
      dvccNodes[k].haveProd = 0;
    }
    dvccNodes[k].unique = lo & 0x1FFFFFUL;
    dvccNodes[k].mfg = (uint16_t)(lo >> 21);
    dvccNodes[k].devInst = d[4];
    dvccNodes[k].func = d[5];
    dvccNodes[k].cls = (uint8_t)(d[6] >> 1);
    dvccNodes[k].sysInst = (uint8_t)(d[7] & 0x0F);
    dvccNodes[k].haveName = 1;
    dvccNodes[k].lastMs = now;
  }
  portEXIT_CRITICAL(&dvccCapMux);
}

// PGN 126996 (fast-packet, reassembled by the library): model names the node, sw version dates the GX's DVCC behavior.
void dvccNoteProductInfo(const tN2kMsg &N2kMsg) {
  if (!dvccNodes) return;
  unsigned short n2kVer = 0, prodCode = 0;
  unsigned char cert = 0, loadEq = 0;
  char model[33] = { 0 }, sw[33] = { 0 }, modelVer[33] = { 0 }, serial[33] = { 0 };
  if (!ParseN2kPGN126996(N2kMsg, n2kVer, prodCode, sizeof(model), model, sizeof(sw), sw,
                         sizeof(modelVer), modelVer, sizeof(serial), serial, cert, loadEq)) return;
  uint32_t now = millis();
  portENTER_CRITICAL(&dvccCapMux);
  int k = dvccNodeSlot((uint8_t)N2kMsg.Source);
  if (k >= 0) {
    dvccNodes[k].prodCode = prodCode;
    dvccCopyPlainText(dvccNodes[k].model, sizeof(dvccNodes[k].model), model);
    dvccCopyPlainText(dvccNodes[k].sw, sizeof(dvccNodes[k].sw), sw);
    dvccCopyPlainText(dvccNodes[k].serial, sizeof(dvccNodes[k].serial), serial);
    dvccNodes[k].haveProd = 1;
    dvccNodes[k].lastMs = now;
  }
  portEXIT_CRITICAL(&dvccCapMux);
}

// CSV2 identity of the current limit sender; refreshed even with follow off (observe-before-enable).
static void dvccAuthIdentityRefresh() {
  uint16_t mfg = 0, prod = 0;
  if (dvccNodes && dvccRxSrcAddr != 255 && dvccRxSrcAddr != DVCC_ADDR_WIFI) {
    portENTER_CRITICAL(&dvccCapMux);
    for (uint8_t i = 0; i < dvccNodeCount; i++) {
      if (dvccNodes[i].addr != dvccRxSrcAddr) continue;
      mfg = dvccNodes[i].mfg;
      // 0xFFFF is 126996's "not available" (an Ekrano GX sends it), so it falls through to the VREG product id.
      prod = (dvccNodes[i].prodCode && dvccNodes[i].prodCode != 0xFFFF) ? dvccNodes[i].prodCode : dvccNodes[i].vicProdId;
      break;
    }
    portEXIT_CRITICAL(&dvccCapMux);
  }
  dvccAuthMfg = mfg;
  dvccAuthProd = prod;
}

static void dvccCaptureFrame(unsigned long id, unsigned char len, const unsigned char *buf) {
  if (!dvccCapRing) return;
  uint32_t now = millis();
  static uint32_t bucketMs = 0;
  static uint8_t bucket = 0;
  if (now - bucketMs >= 1000UL) {
    bucketMs = now;
    bucket = 0;
  }
  if (bucket >= 20) return;
  if (dvccCapPause) return;  // /dvccCapture is snapshotting the ring; dropping a frame beats tearing one
  static uint32_t dedupKey[16];
  static uint32_t dedupMs[16];
  // Key covers the FULL payload: identical repeats collapse, but a frame whose limit VALUE
  // changed must never dedup away — a GX limit ramp is exactly what a capture is for.
  uint32_t key = (uint32_t)id;
  for (uint8_t b = 0; b < len && b < 8; b++) key = key * 31u + buf[b];
  uint8_t slot = key & 0x0F;
  if (dedupKey[slot] == key && (uint32_t)(now - dedupMs[slot]) < 2000UL) return;
  dedupKey[slot] = key;
  dedupMs[slot] = now;
  bucket++;
  // Pause re-checked under dvccCapMux: the reader (other core) sets it under the same lock, so a
  // slot write either finishes or backs off, never tears.
  portENTER_CRITICAL(&dvccCapMux);
  if (!dvccCapPause) {
    DvccCapEntry &e = dvccCapRing[dvccCapHead];
    e.ms = now;
    e.id = (uint32_t)id;
    e.len = (len > 8) ? 8 : len;
    memset(e.data, 0, sizeof(e.data));
    memcpy(e.data, buf, e.len);
    dvccCapHead = (uint16_t)((dvccCapHead + 1) % DVCC_CAP_N);
    if (dvccCapCount < DVCC_CAP_N) dvccCapCount++;
  }
  portEXIT_CRITICAL(&dvccCapMux);
}

// RV-C Table 5.3 uint16 scalings: voltage 0.05 V/bit (>64250 = not available);
// current 0.05 A/bit offset −1600 A (0x7D00 = 0 A; >64250 = not available).
static inline float rvcU16ToVolts(uint16_t raw) {
  return (raw > 64250U) ? NAN : raw * 0.05f;
}
static inline float rvcU16ToAmps(uint16_t raw) {
  return (raw > 64250U) ? NAN : (raw - 32000.0f) * 0.05f;
}

// Mailbox write for a decoded limit pair (either dialect); flap detection must run here.
static void dvccIngest(float cvl, float ccl, uint8_t srcAddr, uint8_t priority, uint8_t chgState) {
  if (!isnan(cvl)) {
    if (!isnan(dvccFlapLastCvl) && fabsf(cvl - dvccFlapLastCvl) > DVCC_FLAP_DELTA_V * ((float)SYSTEM_VOLTAGE_CLASS / 12.0f)) {
      uint32_t nowMs = millis();
      if (dvccFlapWindowStartMs == 0 || (uint32_t)(nowMs - dvccFlapWindowStartMs) > DVCC_FLAP_WINDOW_MS) {
        dvccFlapWindowStartMs = nowMs;
        dvccFlapCount = 1;
      } else if (++dvccFlapCount > DVCC_FLAP_COUNT) {
        dvccFlapLatch = true;  // dvccTick converts this to the UNTRUSTED latch within 1 s
        dvccFlapVal = cvl;
      }
    }
    dvccFlapLastCvl = cvl;
  }
  dvccRxCvl = cvl;
  dvccRxCcl = ccl;
  dvccRxCclAltBasis = false;   // battery basis; the Victron merge marks a WiFi winner after this call
  dvccRxSrcAddr = srcAddr;
  dvccRxPriority = priority;
  dvccRxChgState = chgState;
  dvccRxLastMs = millis();
  dvccRxCount++;
  MARK_FRESH(IDX_DVCC);
}

// RV-C: one authority at a time. A different sender is accepted only with strictly higher
// device priority, or after the current authority has gone silent (VSR-style arbitration).
static bool dvccRvcAcceptSender(uint8_t srcAddr, uint8_t priority) {
  if (dvccRxSrcAddr == 255 || srcAddr == dvccRxSrcAddr) return true;
  if (priority > dvccRxPriority) return true;
  return (uint32_t)(millis() - dvccRxLastMs) > DVCC_HANDOFF_SILENCE_MS;
}

// A node whose address claim names another maker is repeating a Victron register, not setting a limit: every alternator
// that follows DVCC broadcasts back the 0x2015 it was sent. A node not yet identified is accepted.
static bool dvccVicForeign(uint8_t src) {
  if (!dvccNodes) return false;
  bool foreign = false;
  portENTER_CRITICAL(&dvccCapMux);
  for (uint8_t i = 0; i < dvccNodeCount; i++) {
    if (dvccNodes[i].addr != src) continue;
    foreign = dvccNodes[i].haveName && dvccNodes[i].mfg != 358;
    break;
  }
  portEXIT_CRITICAL(&dvccCapMux);
  return foreign;
}

// Victron: no instance field on the VREG carrier, so each sending address keeps its own slot (-1 = not accepted). Four
// senders fill the table; a fifth is ignored until one has been silent for the Silence Timeout and the merge frees it.
static int dvccVicSender(uint8_t src) {
  if (dvccVicForeign(src)) return -1;
  int freeSlot = -1;
  for (uint8_t i = 0; i < DVCC_VIC_SND_N; i++) {
    if (dvccVicSnd[i].used && dvccVicSnd[i].addr == src) return (int)i;
    if (!dvccVicSnd[i].used && freeSlot < 0) freeSlot = (int)i;
  }
  if (freeSlot < 0) return -1;
  DvccVicSnd &s = dvccVicSnd[freeSlot];
  s.used = true;
  s.addr = src;
  s.cvl = s.ccl = NAN;
  s.cut = false;
  s.cvlMs = s.cclMs = s.cutMs = 0;
  s.lastMs = millis();
  return freeSlot;
}

// Victron VREG 0x351 payload (PROVISIONAL until §8a capture validation): mirrors the de-facto
// BMS-Can 0x351 register it is named after — CVL u16 0.1 V/bit, CCL s16 0.1 A/bit, little-endian.
static bool dvccDecodeVreg351(const unsigned char *p, int len, float &cvl, float &ccl) {
  if (len < 4) return false;
  uint16_t rawV = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
  int16_t rawA = (int16_t)((uint16_t)p[2] | ((uint16_t)p[3] << 8));
  if (rawV == 0xFFFF) return false;
  cvl = rawV * 0.1f;
  ccl = (rawA == (int16_t)0x7FFF) ? NAN : rawA * 0.1f;
  return true;
}

static inline float dvccLower(float a, float b) {
  if (isnan(a)) return b;
  if (isnan(b)) return a;
  return (b < a) ? b : a;
}

// The Victron source is one authority on two carriers: VE.Can (the held registers) and WiFi (/gxLimits). A carrier counts
// only while heard within Silence Timeout, and the lower of the fresh values wins. Runs on every accepted VE.Can register
// and every taken WiFi post, so the trust machine still sees each update.
static void dvccVicIngestMerged() {
  uint32_t now = millis();
  uint32_t silenceMs = (uint32_t)dvccSilenceS * 1000UL;
  if (dvccVicCanMs != 0 && (uint32_t)(now - dvccVicCanMs) > silenceMs) {
    // VE.Can alone went silent while WiFi kept the authority alive: the same clear a whole-authority silence does.
    dvccVicClearSenders();
    dvccVicCanMs = 0;
  }
  if (!isnan(dvccVicShare) && (dvccVicCanMs == 0 || (uint32_t)(now - dvccVicShareMs) > DVCC_VIC_SHARE_MS)) {
    dvccVicShare = NAN;
    dvccVicShareGone = true;
  }
  // Held registers older than max(Silence Timeout, 60 s) drop: Victron's contract repeats limits more than once a minute.
  // dvccVicCutHold = owner choice to keep a stale do-not-charge until cleared or until its sender goes silent.
  uint32_t maxAgeMs = (uint32_t)max(dvccSilenceS, 60) * 1000UL;
  float canCvl = NAN, canCcl = NAN;
  bool canCut = false;
  uint8_t cvlAddr = 255, cclAddr = 255;
  for (uint8_t i = 0; i < DVCC_VIC_SND_N; i++) {
    DvccVicSnd &s = dvccVicSnd[i];
    if (!s.used) continue;
    if (dvccVicForeign(s.addr)) {  // identified after it was accepted (its claim answered our join-time request)
      s.used = false;
      continue;
    }
    if ((uint32_t)(now - s.lastMs) > silenceMs) {  // this sender went silent: everything it held goes, a held cut included
      s.used = false;
      continue;
    }
    if ((uint32_t)(now - s.cvlMs) > maxAgeMs) s.cvl = NAN;
    if ((uint32_t)(now - s.cclMs) > maxAgeMs) s.ccl = NAN;
    if (dvccVicCutHold != 1 && (uint32_t)(now - s.cutMs) > maxAgeMs) s.cut = false;
    if (!isnan(s.cvl) && (isnan(canCvl) || s.cvl < canCvl)) { canCvl = s.cvl; cvlAddr = s.addr; }
    if (s.cut) { canCut = true; cclAddr = s.addr; }
    else if (!canCut && !isnan(s.ccl) && (isnan(canCcl) || s.ccl < canCcl)) { canCcl = s.ccl; cclAddr = s.addr; }
  }
  bool canFresh = (dvccVicCanMs != 0);
  // VE.Can is followed only with transmit on: telling the GX from an alternator regulator re-broadcasting its own share
  // (identical frames) needs every sender's address claim, which only the join-time ISO request can get. Still shown.
  bool canUse = canFresh && n2kTxEnable == 1;
  bool wifiFresh = (dvccRxWifiMs != 0) && (uint32_t)(now - dvccRxWifiMs) <= silenceMs;
  dvccRxCanCvl = canFresh ? canCvl : NAN;
  dvccRxCanCcl = canFresh ? (canCut ? 0.0f : canCcl) : NAN;  // do-not-charge = CCL 0 (obey-zero)
  dvccRxCanShare = canFresh ? dvccVicShare : NAN;
  if (!canUse && !wifiFresh) return;  // nothing followable: the trust machine sees silence
  float cvl = canUse ? dvccRxCanCvl : NAN, ccl = canUse ? dvccRxCanCcl : NAN;
  bool cclAlt = false;
  if (wifiFresh) cvl = dvccLower(cvl, dvccRxWifiCvl);
  // CCLs compared as alternator amps: the shares (VE.Can addressed 0x2015, WiFi) are this alternator's already, the battery
  // CCL gets the house-load offset the control loop would add (live shunt only). The winner keeps its own basis.
  const float shares[2] = { canUse ? dvccRxCanShare : NAN, wifiFresh ? dvccRxWifiCcl : NAN };
  for (uint8_t i = 0; i < 2; i++) {
    if (isnan(shares[i])) continue;
    float curAsAlt = (!cclAlt && !isnan(ccl) && HAS_BATT_SHUNT && bcurFresh()) ? fmaxf(0.0f, ccl + loadOffsetFilt) : ccl;
    if (isnan(curAsAlt) || shares[i] < curAsAlt) { ccl = shares[i]; cclAlt = true; }
  }
  uint8_t who = (cvlAddr != 255) ? cvlAddr : (cclAddr != 255) ? cclAddr : dvccVicLastAddr;
  dvccIngest(cvl, ccl, canUse ? who : (uint8_t)DVCC_ADDR_WIFI, 0, 0);
  dvccRxCclAltBasis = cclAlt;
}

// One Victron VREG register; p = the register value (the bytes after the vreg id, on both carriers). 0x2001 (what a GX sends, per Victron, spec §17)
// and 0x2016: un16 0.01 V; 0x2015: un16 0.1 A; 0xFFFF = not available. 0x2108 layout is from Victron's
// Lynx Smart BMS decoder (spec §14); its id and the 0x351 guess are capture-pending. Fail-safe if wrong:
// CVL only clamps down, CCL only lowers a min-selected ceiling. True = id recognized, even if the sender was refused.
// toUs = the frame was addressed to this node, which turns 0x2015 into the GX's share for this alternator.
static bool dvccVicHandleReg(uint16_t vreg, const unsigned char *p, int len, uint8_t src, bool toUs) {
  uint32_t now = millis();
  int k = -1;
  if (vreg == 0x2015 && toUs) {  // the GX's current share for this alternator (spec §20), never the battery's limit
    if (len < 2) return false;
    if (dvccVicForeign(src)) return true;
    uint16_t raw = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
    dvccVicShare = (raw == 0xFFFF) ? NAN : raw * 0.1f;
    dvccVicShareMs = now;
    // Accepted: broadcast back byte for byte (Revatek's shipped reply). A 0xFFFF withdrawal is echoed too: VE.Can confirms
    // every successful command by broadcasting the new value.
    for (uint8_t i = 0; i < 4; i++) dvccVicEchoVal[i] = (i < len) ? p[i] : 0;
    dvccVicEchoDue = true;
  } else if (vreg == 0x0351) {
    float cvl = NAN, ccl = NAN;
    if (!dvccDecodeVreg351(p, len, cvl, ccl)) return false;
    if ((k = dvccVicSender(src)) < 0) return true;
    dvccVicSnd[k].cvl = cvl;
    dvccVicSnd[k].ccl = ccl;
    dvccVicSnd[k].cvlMs = dvccVicSnd[k].cclMs = now;
  } else if (vreg == 0x2001 || vreg == 0x2016) {  // target voltage → CVL (0x2001 is the one a GX broadcasts)
    if (len < 2) return false;
    uint16_t raw = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
    if ((k = dvccVicSender(src)) < 0) return true;
    // 0xFFFF is a withdrawal, not a value: the GX can drop the limit while frames keep flowing. Clearing
    // lets dvccTick fall to WAITING within 1 s instead of holding the last clamp until silence timeout.
    dvccVicSnd[k].cvl = (raw == 0xFFFF) ? NAN : raw * 0.01f;
    dvccVicSnd[k].cvlMs = now;
  } else if (vreg == 0x2015) {  // broadcast current limit → battery CCL (un16; 0xFFFF clears the held limit, it is NOT a value)
    if (len < 2) return false;
    uint16_t raw = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
    if ((k = dvccVicSender(src)) < 0) return true;
    dvccVicSnd[k].ccl = (raw == 0xFFFF) ? NAN : raw * 0.1f;
    dvccVicSnd[k].cclMs = now;
  } else if (vreg == 0x2108) {  // VE_REG_BMS_IO: 2-bit fields, allowed-to-charge at bits 2-3
    // (0 unknown, 1 allowed, 2/3 not; dbus-ble-sensors/src/victron-lsbms.c). Revatek's whole-byte ==2
    // reading is ORed in until a capture decides: a spurious cut is the safe error. 0xFF = NA, never a cut.
    if (len < 1 || p[0] == 0xFF) return false;
    if ((k = dvccVicSender(src)) < 0) return true;
    uint8_t atc = (uint8_t)((p[0] >> 2) & 0x03);
    dvccVicSnd[k].cut = (atc >= 2) || (p[0] == 2);
    dvccVicSnd[k].cutMs = now;
  } else if (vreg == 0x0100) {  // VE_REG_PRODUCT_ID — identity only, never a limit
    // Returns false on purpose: the caller then retries the other VREG framing, so identity never
    // costs a limit decode on a frame that only coincidentally reads 0x0100.
    if (len >= 3 && dvccNodes) {
      uint16_t pid = (uint16_t)p[1] | ((uint16_t)p[2] << 8);  // value 00 <id lo> <id hi> FE (Ekrano: 00 13 C0 FE = 0xC013)
      uint32_t now = millis();
      portENTER_CRITICAL(&dvccCapMux);
      int k = dvccNodeSlot(src);
      if (k >= 0) {
        dvccNodes[k].vicProdId = pid;
        dvccNodes[k].lastMs = now;
      }
      portEXIT_CRITICAL(&dvccCapMux);
    }
    return false;
  } else {
    return false;
  }
  // Re-ingest the held set, merged with WiFi, so the trust machine sees the combined view.
  if (k >= 0) dvccVicSnd[k].lastMs = now;
  dvccVicLastAddr = src;
  dvccVicCanMs = now;
  MARK_FRESH(IDX_DVCC_VECAN);
  dvccVicIngestMerged();
  return true;
}

static void dvccVicQueueNack(uint8_t dest, uint16_t reg, uint16_t code) {
  if (dvccVicNackN >= sizeof(dvccVicNackQ) / sizeof(dvccVicNackQ[0])) {
    dvccVicNackLost = true;
    dvccVicNackLostReg = reg;
    return;
  }
  dvccVicNackQ[dvccVicNackN].dest = dest;
  dvccVicNackQ[dvccVicNackN].reg = reg;
  dvccVicNackQ[dvccVicNackN].code = code;
  dvccVicNackN++;
}

// The capacity is offered (0xEDF0 answered with a value, 0x2015 taken) while follow is on, set to Victron, and not latched
// untrusted. The state machine's own WAITING/SETTLING/STALE do not withdraw it: the GX's share is what ends them.
static bool dvccVicOffering() {
  return dvccEn == 1 && dvccSrcType == 0 && dvccState != DVCC_UNTRUSTED;
}

// The DVCC current handshake, this node's side (spec §20): a GX asks for the capacity with a read request (VREG 0x0001,
// regId in bytes 4-5, AND mask in bytes 6-7), then sends its share as 0x2015 to this address. VE.Can's minimum rule (VE.Can
// registers v24 §1.1): every request or command addressed to this node gets the value or a NACK; a broadcast one is never
// NACKed. 0xEDF0 is the only readable register; not offered, it is refused with 0x8100. Registers the follow decoder takes
// (0x0100, 0x0351, 0x2001, 0x2016, 0x2108) and 0x2015 while offered fall through to it; 0x0002 (VACK) is never answered.
// Runs ahead of the receive gate, since a request needs an answer whenever this node is on the bus. True = handled here.
static bool dvccVicServiceAddressed(uint8_t src, uint8_t dest, const unsigned char *buf, unsigned char len) {
  if (!n2kNodeActive || n2kTxEnable != 1 || len < 4) return false;
  uint8_t self = NMEA2000.GetN2kSource();
  if (self > 251 || (dest != self && dest != 0xFF)) return false;
  if ((((uint16_t)buf[0] | ((uint16_t)buf[1] << 8)) & 0x07FF) != 358) return false;
  uint16_t vreg = (uint16_t)buf[2] | ((uint16_t)buf[3] << 8);
  bool offering = dvccVicOffering();
  if (vreg == 0x0001) {
    if (len < 6) return true;
    uint16_t want = (uint16_t)buf[4] | ((uint16_t)buf[5] << 8);
    uint16_t mask = (len >= 8) ? (uint16_t)((uint16_t)buf[6] | ((uint16_t)buf[7] << 8)) : 0xFFFF;
    bool asksCap = ((0xEDF0 & mask) == (want & mask));
    if (asksCap && offering) dvccVicCapDue = true;
    else if (dest == self) dvccVicQueueNack(src, want, asksCap ? 0x8100 : 0x8000);
    return true;
  }
  if (dest != self || vreg == 0x0002) return false;
  if (vreg == 0x2015) {
    if (offering) return false;
    dvccVicQueueNack(src, 0x2015, 0x8100);
    return true;
  }
  if (vreg == 0x0100 || vreg == 0x0351 || vreg == 0x2001 || vreg == 0x2016 || vreg == 0x2108) return false;
  dvccVicQueueNack(src, vreg, (vreg == 0xEDF0) ? 0x8200 : 0x8000);  // 0x8200 = command not supported (0xEDF0 is read-only)
  return true;
}

// Capacity advertised in 0xEDF0 (un16, 0.1 A): the Command Limit within the largest Charge Rate Limits entry, the most
// this alternator is ever asked for. The same figure the GX app gives dvcc.py (xreg_core.py _charge_current_limit).
static uint16_t dvccVicCapacityRaw() {
  float top = 0.0f;
  for (int i = 0; i < RPM_TABLE_SIZE; i++)
    if (rpmCapCurrentTable[i] > top) top = rpmCapCurrentTable[i];
  float cap = MaxTableValue;
  if (top > 0.0f && (!(cap > 0.0f) || top < cap)) cap = top;
  if (!(cap > 0.0f)) return 0xFFFF;
  return (uint16_t)constrain(lroundf(cap * 10.0f), 0L, 0xFFFEL);
}

// One owed VREG frame on PGN 0xEF00 (spec §20), refusals first; false = nothing owed. Header 66 99 is the GX's own:
// manufacturer 358, reserved bits set, industry group 4. Unused value bytes are 0, as in the GX's 0x2001.
static bool dvccVicTxCompose(tN2kMsg &m) {
  uint8_t dest = 0xFF;
  uint16_t vreg;
  uint8_t v[4] = { 0, 0, 0, 0 };
  if (dvccVicNackN > 0) {
    DvccVicNack n = dvccVicNackQ[0];
    for (uint8_t i = 1; i < dvccVicNackN; i++) dvccVicNackQ[i - 1] = dvccVicNackQ[i];
    dvccVicNackN--;
    dest = n.dest;  // a refusal goes back to the asker: 0x0002, then the register, then the code
    vreg = 0x0002;
    v[0] = (uint8_t)(n.reg & 0xFF);
    v[1] = (uint8_t)(n.reg >> 8);
    v[2] = (uint8_t)(n.code & 0xFF);
    v[3] = (uint8_t)(n.code >> 8);
  } else if (dvccVicNackLost) {
    dvccVicNackLost = false;
    vreg = 0x0002;  // broadcast 0x8500: a refusal could not be sent for lack of room
    v[0] = (uint8_t)(dvccVicNackLostReg & 0xFF);
    v[1] = (uint8_t)(dvccVicNackLostReg >> 8);
    v[2] = 0x00;
    v[3] = 0x85;
  } else if (dvccVicCapGoneDue) {
    dvccVicCapGoneDue = false;
    dvccVicCapSent = 0xFFFF;
    vreg = 0xEDF0;
    v[0] = v[1] = 0xFF;
  } else if (dvccVicCapDue) {
    dvccVicCapDue = false;
    dvccVicCapSent = dvccVicCapacityRaw();
    vreg = 0xEDF0;
    v[0] = (uint8_t)(dvccVicCapSent & 0xFF);
    v[1] = (uint8_t)(dvccVicCapSent >> 8);
  } else if (dvccVicEchoDue) {
    dvccVicEchoDue = false;
    vreg = 0x2015;
    memcpy(v, dvccVicEchoVal, sizeof(v));
  } else if (dvccVicShareGone) {
    dvccVicShareGone = false;
    vreg = 0x2015;
    v[0] = v[1] = 0xFF;
  } else {
    return false;
  }
  m.SetPGN(61184UL);
  m.Priority = 7;
  m.Destination = dest;
  m.AddByte(0x66);
  m.AddByte(0x99);
  m.Add2ByteUInt(vreg);
  for (uint8_t i = 0; i < 4; i++) m.AddByte(v[i]);
  return true;
}

// Owner setting Stop Charging Without Limits: with follow on and nothing being followed, charge nothing. Applied in the
// control loop the same way as a battery's stop-charging command.
bool dvccStopForNoLimits() {
  return dvccEn == 1 && dvccLostStop == 1 && dvccState != DVCC_FOLLOWING;
}

// Victron proprietary fast-packet (126720): 2-byte proprietary header (manufacturer code 358 +
// industry group), then the VREG id. Both plausible framings are tried — vreg id directly at
// bytes 2-3, or after a 1-byte command at bytes 3-4 — until the §8a capture pins the real one.
void VictronVreg126720(const tN2kMsg &N2kMsg) {
  if (dvccSrcType != 0) return;
  if (N2kMsg.DataLen < 6) return;
  // A control vreg is only ours as a broadcast or addressed to our node — an addressed frame to
  // another charger carries THAT node's per-charger allocation, never the battery limit (§13).
  if (N2kMsg.Destination != 0xFF && N2kMsg.Destination != NMEA2000.GetN2kSource()) return;
  uint16_t mfr = ((uint16_t)N2kMsg.Data[0] | ((uint16_t)N2kMsg.Data[1] << 8)) & 0x07FF;
  if (mfr != 358) return;  // Victron manufacturer code
  bool toUs = (N2kMsg.Destination == NMEA2000.GetN2kSource());
  uint16_t reg23 = (uint16_t)N2kMsg.Data[2] | ((uint16_t)N2kMsg.Data[3] << 8);
  bool got = dvccVicHandleReg(reg23, &N2kMsg.Data[4], N2kMsg.DataLen - 4, N2kMsg.Source, toUs);
  if (!got && N2kMsg.DataLen >= 7) {
    uint16_t reg34 = (uint16_t)N2kMsg.Data[3] | ((uint16_t)N2kMsg.Data[4] << 8);
    dvccVicHandleReg(reg34, &N2kMsg.Data[5], N2kMsg.DataLen - 5, N2kMsg.Source, toUs);
  }
}

// ===== NMEA 2000 bus health, raw capture, per-minute history (NMEA2K_TRANSMIT_SPEC.md §16) =====
// Same gate as the ParseMessages call in loop(); "NMEA 2000 running" everywhere in §16 means this.
bool n2kBusRunning() {
  return (NMEA2KData == 1 || n2kTxEnable == 1 || rvcTxEnable == 1 || dvccEn == 1) && hardwarePresent == 1;
}

// Only a real clock counts (a cold-boot estimate does not): same rule as the cloud snapshot stamp.
bool n2kClockTrusted() {
  return clockIsReal();
}

// Core 1 only (the push and n2kBusTick). End state is written before active falls, so a reader that sees state 2
// sees the end stats.
static void canCapStop(uint8_t why) {
  const tNMEA2000_esp32::tBusStats &bs = tNMEA2000_esp32::BusStats;
  uint32_t el = micros() - canCap.startUs;
  canCap.elapsedUs = (why == 1 || el > canCap.durUs) ? canCap.durUs : el;
  canCap.tec1 = bs.tec;
  canCap.rec1 = bs.rec;
  canCap.missed1 = bs.rxMissed;
  canCap.overrun1 = bs.rxOverrun;
  canCap.busOff1 = bs.busOffCount;
  canCap.why = why;
  canCap.stopMs = millis();
  canCap.active = false;
  canCap.state = 2;
}

// Called from both raw taps on Core 1, the ring's only writer: entry first, then the count.
static void canCapPush(unsigned long id, unsigned char len, const unsigned char *buf, uint8_t tx) {
  uint32_t t = micros() - canCap.startUs;
  if (t > canCap.durUs) {
    canCapStop(1);
    return;
  }
  uint32_t n = canCap.count;
  CanCapEntry &e = canCap.ring[n];
  e.us = t;
  e.id = (uint32_t)id;
  e.len = (len > 8) ? 8 : len;
  memcpy(e.data, buf, e.len);
  e.tx = tx;
  if (tx) canCap.txN++;
  canCap.count = n + 1;
  if (n + 1 >= canCap.cap) canCapStop(2);
}

void n2kRawTxTap(unsigned long id, unsigned char len, const unsigned char *buf) {
  if (canCap.active) canCapPush(id, len, buf, 1);
}

// Raw-RX tap (NMEA2000_esp32_xeng fork), loop task core 1, EVERY frame: keep the non-candidate exit cheap.
// Feeds the §8a capture and the single-frame decodes the library can't surface: RV-C DGNs, 0xEF00 VREG.
void dvccRawFrameTap(unsigned long id, unsigned char len, const unsigned char *buf) {
  // Ahead of the gate: bus health and the raw recording take the bus with receive off (§16.2, §16.3).
  if (canCap.active) canCapPush(id, len, buf, 0);
  if (id & (tNMEA2000_esp32::RawSffFlag | tNMEA2000_esp32::RawRtrFlag)) return;  // recorded only: no source address, no PGN
  if (n2kLastSeenMs) n2kLastSeenMs[id & 0xFF] = n2kPassMs;
  uint32_t pgn = (uint32_t)((id >> 8) & 0x1FFFFUL);
  uint8_t pf = (uint8_t)((id >> 16) & 0xFF);
  uint8_t dest = 0xFF;  // PDU2 frames are inherently broadcast
  if (pf < 240) {
    dest = (uint8_t)((id >> 8) & 0xFF);
    pgn &= 0x1FF00UL;  // PDU1 (destination-addressed): low byte is the destination, not part of the PGN
  }
  uint8_t src = (uint8_t)(id & 0xFF);
  bool vicAnswered = (pgn == 61184UL) && dvccVicServiceAddressed(src, dest, buf, len);
  if (NMEA2KData != 1 && dvccEn != 1) return;
  bool candidate = (pgn == 126720UL) || (pgn == 61184UL) || (pgn >= 130560UL && pgn <= 131071UL)  // RV-C DC/battery families + N2K proprietary fast-packet range
                   || (pgn >= 65280UL && pgn <= 65535UL);                                         // single-frame proprietary range
  if (!candidate) return;
  dvccCaptureFrame(id, len, buf);
  if (vicAnswered) return;
  if (dvccSrcType == 1) {
    // RV-C battery authority: DC_SOURCE_STATUS_4 (1FEC9h) / BATTERY_STATUS_4 (1FE92h), single frame
    if ((pgn == 0x1FEC9UL || pgn == 0x1FE92UL) && len >= 7) {
      uint8_t inst = buf[0];
      if (dvccInst != 0 && inst != (uint8_t)dvccInst) return;
      uint8_t prio = (pgn == 0x1FEC9UL) ? buf[1] : 120;  // BATTERY_STATUS_4 has no priority field; treat as BMS-grade
      if (!dvccRvcAcceptSender(src, prio)) return;
      float cvl = rvcU16ToVolts((uint16_t)buf[3] | ((uint16_t)buf[4] << 8));
      float ccl = rvcU16ToAmps((uint16_t)buf[5] | ((uint16_t)buf[6] << 8));
      if (buf[2] == 1) ccl = 0.0f;  // desired charge state 1 = do not charge (stop immediately) — same obey-zero semantics as a literal CCL=0
      if (isnan(cvl) && isnan(ccl)) return;
      dvccIngest(cvl, ccl, src, prio, buf[2]);
    }
    // DC_SOURCE_STATUS_2 (1FFFCh): source temperature of the same instance -> batteryTempF() source 4.
    // Bytes 2-3 LE u16, 0.03125 degC/bit with a -273 degC offset, 0xFFFF = not available.
    if (pgn == 0x1FFFCUL && len >= 4) {
      uint8_t inst = buf[0];
      if (dvccInst != 0 && inst != (uint8_t)dvccInst) return;
      if (!dvccRvcAcceptSender(src, buf[1])) return;
      uint16_t raw = (uint16_t)buf[2] | ((uint16_t)buf[3] << 8);
      if (raw != 0xFFFF) {
        float tC = raw * 0.03125f - 273.0f;
        if (tC >= -40.0f && tC <= 100.0f) {  // same plausibility window as the VE.Direct T field
          rvcRxBattTempF = tC * 1.8f + 32.0f;
          MARK_FRESH(IDX_RVC_BATT_TEMP);
        }
      }
    }
  } else {
    // Victron VREG on the 0xEF00 single-frame carrier: mfr 358 header, vreg id at bytes 2-3 (LE), value from
    // byte 4. Bench-captured from an Ekrano GX 2026-10-25: 0x2001 = 82 05 00 00 (14.10 V), 0x2002 = 16 05 (13.02 V).
    if (pgn == 61184UL && len >= 6) {
      // Broadcast or addressed to us only (§13).
      if (dest != 0xFF && dest != NMEA2000.GetN2kSource()) return;
      uint16_t mfr = ((uint16_t)buf[0] | ((uint16_t)buf[1] << 8)) & 0x07FF;
      if (mfr != 358) return;
      uint16_t vreg = (uint16_t)buf[2] | ((uint16_t)buf[3] << 8);
      dvccVicHandleReg(vreg, &buf[4], (int)len - 4, src, dest != 0xFF);
    }
  }
}

// The minute being accumulated; file scope so the cloud block can include it.
static struct {
  bool open;
  uint32_t startMs, stamp;
  uint8_t flags, worst, tec, rec, nodes;
  uint32_t busOff0, rx0, tx0, lost0, berr0;
} n2kMin = {};

// Receive rate over the last full minute with no bus-off, frames/s x 1000; 0 = none measured this boot.
static uint32_t n2kRxRateMilliHz = 0;

bool n2kBusOffStoreReady() {
  if (n2kBo) return true;
  n2kBo = (N2kBusOffStore *)ps_calloc(1, sizeof(N2kBusOffStore));
  if (!n2kBo) return false;
  n2kBo->ver = N2K_BO_VER;
  return true;
}

static uint8_t n2kBusOffKind(const tNMEA2000_esp32::tBusOffEvent &e) {
  if (e.recPeak > 0 || (e.recWarn != 255 && e.recWarn > 0)) return N2K_BO_KIND_NOISY;
  if (e.rxInRun > 0) return N2K_BO_KIND_TXONLY;
  // A live bus at the measured rate gives no frame in the run with probability e^-expected: 5 expected frames keeps a wrong
  // "heard nothing" under 0.7 %.
  uint64_t expectedX1000 = (uint64_t)n2kRxRateMilliHz * e.runMs / 1000ULL;
  return expectedX1000 >= 5000ULL ? N2K_BO_KIND_DEAF : N2K_BO_KIND_SHORT;
}

static const char *const N2K_BO_SAY[5] = {
  "",
  "too short a run to tell why",
  "nothing heard before it, so the regulator's own link to the bus was down (drop cable, its 12 V, or the transceiver)",
  "receive errors as well, so the bus itself was disturbed (terminators, connectors, wiring)",
  "received cleanly until sending failed, so the connection or the bus power dropped out",
};

int n2kBoHoldLeftS() {
  const tNMEA2000_esp32::tBusStats &bs = tNMEA2000_esp32::BusStats;
  if (bs.phase != tNMEA2000_esp32::PHASE_HOLDOFF) return 0;
  int32_t left = (int32_t)(bs.lastBusOffMs + bs.restartWaitMs - pdTICKS_TO_MS(xTaskGetTickCount()));
  return left <= 0 ? 0 : (int)((left + 999) / 1000);
}

// Copies the driver's new bus-off events into the kept record (n2kBo), once a second from n2kBusTick.
static void n2kBusOffCopy() {
  static uint32_t copied = 0;   // driver events copied so far
  static int pendSlot = -1;     // record still waiting for its recovery time, and its driver event
  static uint32_t pendIdx = 0;
  const uint32_t n = tNMEA2000_esp32::BusOffEventCount();
  if (n == copied && pendSlot < 0) return;
  if (!n2kBusOffStoreReady()) return;
  tNMEA2000_esp32::tBusOffEvent e;
  if (pendSlot >= 0 && tNMEA2000_esp32::GetBusOffEvent(pendIdx, e) && e.recoverMs != tNMEA2000_esp32::RECOVER_PENDING) {
    n2kBoSeq = n2kBoSeq + 1;
    __sync_synchronize();
    n2kBo->rec[pendSlot].recoverMs = e.recoverMs;
    __sync_synchronize();
    n2kBoSeq = n2kBoSeq + 1;
    pendSlot = -1;
  }
  if (n - copied > tNMEA2000_esp32::BUSOFF_EVENTS) copied = n - tNMEA2000_esp32::BUSOFF_EVENTS;   // the driver no longer holds older ones
  const uint32_t tickNow = pdTICKS_TO_MS(xTaskGetTickCount());
  const bool ck = n2kClockTrusted();
  const uint32_t ep = ck ? (uint32_t)getCurrentTimestamp() : 0;
  for (; copied < n; copied++) {
    if (!tNMEA2000_esp32::GetBusOffEvent(copied, e)) continue;
    N2kBusOffRec r = {};
    r.stamp = ck ? ep - (tickNow - e.ms) / 1000UL : e.ms / 1000UL;
    r.flags = ck ? 0 : 1;
    r.session = g_sessionId;
    r.runMs = e.runMs;
    r.rxInRun = e.rxInRun;
    r.berrInRun = e.berrInRun;
    r.climbMs = e.climbMs;
    r.recoverMs = e.recoverMs;
    r.waitMs = e.waitMs;
    r.tecWarn = e.tecWarn;
    r.recWarn = e.recWarn;
    r.recPeak = e.recPeak;
    r.streak = e.streak;
    r.kind = n2kBusOffKind(e);
    const uint8_t lastSlot = (uint8_t)((n2kBo->head + N2K_BO_N - 1) % N2K_BO_N);
    const N2kBusOffRec *last = n2kBo->count ? &n2kBo->rec[lastSlot] : nullptr;
    const bool fold = last && e.streak >= N2K_BO_KEEP_STREAK && last->streak >= N2K_BO_KEEP_STREAK && last->session == g_sessionId;
    uint8_t slot;
    n2kBoSeq = n2kBoSeq + 1;
    __sync_synchronize();
    if (fold) {
      r.streak = last->streak;
      r.repeats = last->repeats < 65535 ? (uint16_t)(last->repeats + 1) : 65535;
      slot = lastSlot;
    } else {
      slot = n2kBo->head;
      n2kBo->head = (uint8_t)((n2kBo->head + 1) % N2K_BO_N);
      if (n2kBo->count < N2K_BO_N) n2kBo->count++;
    }
    n2kBo->rec[slot] = r;
    n2kBo->total++;
    __sync_synchronize();
    n2kBoSeq = n2kBoSeq + 1;
    pendSlot = (r.recoverMs == tNMEA2000_esp32::RECOVER_PENDING) ? slot : -1;
    pendIdx = copied;
    n2kBoKindLast = r.kind;
    if (!fold) {
      uint32_t rv = r.runMs;
      const char *ru = "ms";
      if (rv >= 600000UL) { rv /= 60000UL; ru = "min"; }
      else if (rv >= 10000UL) { rv /= 1000UL; ru = "s"; }
      queueConsoleMessageF("NMEA2000: bus-off after %lu %s running (%lu frames received, receive errors peaked at %u): %s. Restart hold-off %u s",
                           (unsigned long)rv, ru, (unsigned long)r.rxInRun, (unsigned)r.recPeak, N2K_BO_SAY[r.kind],
                           (unsigned)(r.waitMs / 1000U));
    } else if (r.repeats == 1) {
      queueConsoleMessageF("NMEA2000: bus-offs continue every %u s; from here each one is counted in a single record (/n2kbusoffs.csv)",
                           (unsigned)(r.waitMs / 1000U));
    }
  }
}

// One line per verdict, indexed by code - 1; every format takes (number, TEC, REC).
static const char *const N2K_BUS_SAY[5] = {
  "NMEA2000: bus OK, %lu other devices heard (TEC %lu, REC %lu)",
  "NMEA2000: nothing heard on the bus for %lu s (TEC %lu, REC %lu)",
  "NMEA2000: errors receiving from the bus (%lu bus errors in the last minute, TEC %lu, REC %lu) - check both terminators and the connectors",
  "NMEA2000: no other device is acknowledging our messages (%lu frames in 10 s, TEC %lu, REC %lu) - check bus power on connector pins 2-3",
  "NMEA2000: bus-off, the CAN controller restarted (%lu times since boot, TEC %lu, REC %lu) - check the cable and the bus power",
};

// 1 Hz on Core 1, called every pass with the bus on or off. A few compares a second, a 256-entry count, one row write
// a minute; never formats anything but the rare console line.
void n2kBusTick() {
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  if ((uint32_t)(now - lastMs) < 1000UL) return;
  lastMs = now;
  const tNMEA2000_esp32::tBusStats &bs = tNMEA2000_esp32::BusStats;
  bool running = n2kBusRunning();
  n2kBusOffCopy();

  // Recording: end time on a silent bus, the bus stopping, and the 15-minute free of a finished ring.
  if (canCap.active) {
    if (!running) canCapStop(3);
    else if ((uint32_t)(micros() - canCap.startUs) > canCap.durUs) canCapStop(1);
  } else if (canCap.state == 2 && (uint32_t)(now - canCap.stopMs) > 15UL * 60000UL) {
    CanCapEntry *old = nullptr;
    portENTER_CRITICAL(&canCapMux);
    if (canCap.state == 2 && canCap.dlRefs == 0) {
      old = canCap.ring;
      canCap.ring = nullptr;
      canCap.cap = 0;
      canCap.count = 0;
      canCap.state = 0;
    }
    portEXIT_CRITICAL(&canCapMux);
    if (old) free(old);
  }

  static bool wasRunning = false;
  static uint32_t lostPrev = 0, ovrPrev = 0, ovrRun = 0, ovrSaid = 0, runSinceMs = 0, rxPrev = 0, boPrev = 0, lastRxMs = 0, lastBoMs = 0;
  // Bus errors counted for code 3 only across ticks that received frames with TEC < 128 on both ends: alone on the wire our
  // own ACK-error retransmits also count as bus errors, and they must not read as receive errors once a peer appears.
  static uint32_t berrHist[6];  // counted bus-error total every 10 s; the slot at berrIdx is the one from ~60 s ago
  static uint32_t berrPrevRaw = 0, berrCounted = 0;
  static bool berrPrevOk = false;
  static uint8_t berrIdx = 0, berrTick = 0;
  static uint8_t cand = 0, said = 0;
  static uint32_t candMs = 0, lostSaid = 0, lostSaidMs = 0;
  uint32_t ovr = bs.rxOverrun, lost = bs.rxMissed + ovr, rxNow = bs.rxFrames, boNow = bs.busOffCount, berrNow = bs.busErrors;
  // Losses from while the drain was off are by design (the queue filling during setup, or with receive switched off), and
  // BusStats publishes them up to 1 s late (errorMonitorTask's poll): billed only from 2 s into a running stretch.
  if (!running) runSinceMs = 0;
  else if (runSinceMs == 0) runSinceMs = now ? now : 1;
  if (running && (uint32_t)(now - runSinceMs) >= 2000UL) {
    n2kRxLostRun += lost - lostPrev;
    ovrRun += ovr - ovrPrev;
  }
  lostPrev = lost;
  ovrPrev = ovr;
  const bool gotRx = (rxNow != rxPrev);
  if (gotRx) { rxPrev = rxNow; lastRxMs = now; }
  if (boNow != boPrev) { boPrev = boNow; lastBoMs = now; }

  if (n2kMin.open && (!running || (uint32_t)(now - n2kMin.startMs) >= 60000UL)) {
    N2kBusRow r;
    r.stamp = n2kMin.stamp;
    r.flags = n2kMin.flags;
    r.worst = n2kMin.worst;
    r.tecMax = n2kMin.tec;
    r.recMax = n2kMin.rec;
    r.nodesMax = n2kMin.nodes;
    r.busOffs = (uint8_t)min(boNow - n2kMin.busOff0, (uint32_t)255);
    r.txFrames = (uint16_t)min(bs.txFrames - n2kMin.tx0, (uint32_t)65535);
    r.rxFrames = rxNow - n2kMin.rx0;
    r.rxLost = (uint16_t)min(n2kRxLostRun - n2kMin.lost0, (uint32_t)65535);
    r.busErrors = (uint16_t)min(berrNow - n2kMin.berr0, (uint32_t)65535);
    const uint32_t minMs = now - n2kMin.startMs;
    if (running && r.busOffs == 0 && minMs >= 60000UL) n2kRxRateMilliHz = (uint32_t)((uint64_t)r.rxFrames * 1000000ULL / minMs);
    n2kBusLogSeq = n2kBusLogSeq + 1;
    __sync_synchronize();
    n2kBusLog[n2kBusLogHead] = r;
    n2kBusLogHead = (uint16_t)((n2kBusLogHead + 1) % N2K_BUSLOG_N);
    if (n2kBusLogCount < N2K_BUSLOG_N) n2kBusLogCount++;
    __sync_synchronize();
    n2kBusLogSeq = n2kBusLogSeq + 1;
    n2kMin.open = false;
    // Lost frames are our drain, never the owner's wiring: console and CSV2 only, at most one line per 10 minutes.
    if (n2kRxLostRun != lostSaid && (lostSaidMs == 0 || (uint32_t)(now - lostSaidMs) >= 600000UL)) {
      // Queue full = the loop drained too slowly for a burst; overrun = the receive interrupt was held off (it is not in
      // IRAM in this core, so a flash write defers it) and the controller's own buffer filled.
      uint32_t n = n2kRxLostRun - lostSaid, o = ovrRun - ovrSaid;
      queueConsoleMessageF("NMEA2000: %lu received frames lost since the last report (%lu since boot): %lu with the receive queue full, %lu to a controller overrun",
                           (unsigned long)n, (unsigned long)n2kRxLostRun, (unsigned long)(n - o), (unsigned long)o);
      lostSaid = n2kRxLostRun;
      ovrSaid = ovrRun;
      lostSaidMs = now;
    }
  }

  if (!running) {
    wasRunning = false;
    n2kBusVerdictCode = 0;
    n2kNodesHeard = 0;
    cand = said = 0;
    return;
  }
  if (!wasRunning) {
    wasRunning = true;
    berrPrevRaw = berrNow;
    berrPrevOk = false;
    for (uint8_t i = 0; i < 6; i++) berrHist[i] = berrCounted;
    if (!n2kLastSeenMs) {
      n2kLastSeenMs = (uint32_t *)ps_malloc(256 * sizeof(uint32_t));
      if (n2kLastSeenMs) memset(n2kLastSeenMs, 0, 256 * sizeof(uint32_t));
    }
    if (!n2kBusLog) {
      n2kBusLog = (N2kBusRow *)ps_malloc(sizeof(N2kBusRow) * N2K_BUSLOG_N);
      if (!n2kBusLog) queueConsoleMessage("NMEA2000: bus history PSRAM alloc failed (history and the daily bus summary unavailable)");
    }
  }
  const bool berrOkNow = gotRx && bs.tec < 128;
  if (berrPrevOk && berrOkNow) berrCounted += berrNow - berrPrevRaw;
  berrPrevRaw = berrNow;
  berrPrevOk = berrOkNow;
  if (++berrTick >= 10) {
    berrTick = 0;
    berrHist[berrIdx] = berrCounted;
    berrIdx = (uint8_t)((berrIdx + 1) % 6);
  }
  uint32_t berrPerMin = berrCounted - berrHist[berrIdx];

  int self = (n2kSrcAddrLive >= 0 && n2kSrcAddrLive <= 251) ? n2kSrcAddrLive : -1;
  uint16_t nodes = 0;
  if (n2kLastSeenMs) {
    for (int a = 0; a < 255; a++) {
      uint32_t t = n2kLastSeenMs[a];
      if (t != 0 && a != self && (uint32_t)(now - t) <= N2K_HEARD_MS) nodes++;
    }
  }
  n2kNodesHeard = nodes;

  // §16.2 table, first match wins. 128 / 96: error-passive and the TWAI default warning limit.
  uint32_t tec = bs.tec, rec = bs.rec;
  bool rx10 = lastRxMs != 0 && (uint32_t)(now - lastRxMs) <= 10000UL;
  bool rxHeard = lastRxMs != 0 && (uint32_t)(now - lastRxMs) <= N2K_HEARD_MS;
  uint8_t v;
  // Also while the controller sits in bus-off / recovering: a bus held dominant never gives recovery its 128 idle sequences.
  if ((lastBoMs != 0 && (uint32_t)(now - lastBoMs) < 60000UL) || bs.state == 2 || bs.state == 3
      || bs.phase != tNMEA2000_esp32::PHASE_RUNNING) v = 5;
  else if ((n2kTxEnable == 1 || rvcTxEnable == 1) && tec >= 128 && rec < 96 && !rx10) v = 4;
  else if (rec >= 96 || (rx10 && berrPerMin > 10)) v = 3;
  else if (!rxHeard) v = 2;
  else v = 1;
  n2kBusVerdictCode = v;

  if (v != cand) {
    cand = v;
    candMs = now;
  }
  if (cand != said && (uint32_t)(now - candMs) >= 10000UL) {
    said = cand;
    uint32_t num = (cand == 1) ? nodes : (cand == 2) ? N2K_HEARD_MS / 1000UL : (cand == 3) ? berrPerMin : (cand == 5) ? boNow : 0;
    queueConsoleMessageF(N2K_BUS_SAY[cand - 1], (unsigned long)num, (unsigned long)tec, (unsigned long)rec);
  }

  if (n2kBusLog) {
    if (!n2kMin.open) {
      bool ck = n2kClockTrusted();
      n2kMin.open = true;
      n2kMin.startMs = now;
      n2kMin.stamp = ck ? (uint32_t)getCurrentTimestamp() : now / 1000UL;
      n2kMin.flags = ck ? 0 : 1;
      n2kMin.worst = n2kMin.tec = n2kMin.rec = n2kMin.nodes = 0;
      n2kMin.busOff0 = boNow;
      n2kMin.rx0 = rxNow;
      n2kMin.tx0 = bs.txFrames;
      n2kMin.lost0 = n2kRxLostRun;
      n2kMin.berr0 = berrNow;
    }
    if (v > n2kMin.worst) n2kMin.worst = v;
    if (tec > n2kMin.tec) n2kMin.tec = (uint8_t)min(tec, (uint32_t)255);
    if (rec > n2kMin.rec) n2kMin.rec = (uint8_t)min(rec, (uint32_t)255);
    if (nodes > n2kMin.nodes) n2kMin.nodes = (uint8_t)min(nodes, (uint16_t)255);
  }
}

// CLOUD_DAILY_LIST n2k_* rows: the last 24 h of history plus the open minute. Core 1, the history's writer, so no lock.
void n2kBusDailyRefresh() {
  int worst = 0, bo = 0, lost = 0, nodes = 0;
  if (n2kBusLog) {
    bool ck = n2kClockTrusted();
    uint32_t nowUpS = millis() / 1000UL;
    uint32_t nowEp = ck ? (uint32_t)getCurrentTimestamp() : 0;
    for (uint16_t i = 0; i < n2kBusLogCount; i++) {
      const N2kBusRow &r = n2kBusLog[i];
      uint32_t age = (r.flags & 1) ? nowUpS - r.stamp : (ck ? nowEp - r.stamp : 0);
      if (age > 86400UL) continue;
      if (r.worst > worst) worst = r.worst;
      if (r.nodesMax > nodes) nodes = r.nodesMax;
      bo += r.busOffs;
      lost += r.rxLost;
    }
  }
  if (n2kMin.open) {
    if (n2kMin.worst > worst) worst = n2kMin.worst;
    if (n2kMin.nodes > nodes) nodes = n2kMin.nodes;
    bo += (int)(tNMEA2000_esp32::BusStats.busOffCount - n2kMin.busOff0);
    lost += (int)(n2kRxLostRun - n2kMin.lost0);
  }
  n2kDayWorst = worst;
  n2kDayBusOffs = bo;
  n2kDayRxLost = lost;
  n2kDayNodesMax = nodes;
}

// Loop side of /gxLimits. Called every pass, ahead of dvccTick's 1 Hz gate, so each post is ingested on its own: flap
// detection needs every update, and a 1 Hz sample can alias a fast flap to steady. Taken even with follow off (observe mode).
static void dvccWifiTake() {
  static uint32_t seenSeq = 0;
  if (dvccWifiBoxSeq == seenSeq) return;
  portENTER_CRITICAL(&dvccWifiMux);
  float cvl = dvccWifiBoxCvl, ccl = dvccWifiBoxCcl;
  seenSeq = dvccWifiBoxSeq;
  portEXIT_CRITICAL(&dvccWifiMux);
  dvccRxWifiCvl = cvl;
  dvccRxWifiCcl = ccl;
  dvccRxWifiMs = millis();
  MARK_FRESH(IDX_DVCC_WIFI);
  if (dvccSrcType == 0) dvccVicIngestMerged();
}

// vecan-dbus asks for 0xEDF0 once, when this node appears; a NACK then leaves the GX without DVCC current control until
// it restarts. So the capacity is announced unasked (VE.Can: a value changed from outside the bus is broadcast): when it
// becomes offered, after each address claim (2 s settled, as 126998), and on any change; 0xFFFF when it stops being offered.
static void dvccVicAnnounceTick() {
  static bool lastOffer = false;
  static int lastAddr = -1;
  static uint8_t onBusTicks = 0;
  int addr = n2kSrcAddrLive;
  bool onBus = n2kTxEnable == 1 && n2kNodeActive && addr >= 0 && addr <= 251 && NMEA2000.GetN2kSource() == (uint8_t)addr;
  if (!onBus || addr != lastAddr) {
    onBusTicks = 0;
    lastAddr = onBus ? addr : -1;
    lastOffer = false;
    if (!onBus) return;
  }
  if (onBusTicks < 2) {
    onBusTicks++;
    return;
  }
  bool offer = dvccVicOffering();
  if (offer && (!lastOffer || dvccVicCapacityRaw() != dvccVicCapSent)) {
    dvccVicCapGoneDue = false;
    dvccVicCapDue = true;
  } else if (!offer && lastOffer) {
    dvccVicCapDue = false;
    dvccVicCapGoneDue = true;
  }
  lastOffer = offer;
}

// Trust state machine (spec §3), 1 Hz. The clamps are also gated on dvccEn at the application sites, so
// a mid-session disable takes effect before the next tick.
void dvccTick() {
  dvccWifiTake();
  static uint32_t lastTickMs = 0;
  uint32_t now = millis();
  if ((uint32_t)(now - lastTickMs) < 1000UL) return;
  lastTickMs = now;
  dvccAuthIdentityRefresh();
  dvccVicAnnounceTick();

  static uint32_t lastSeenCount = 0;
  static uint32_t settleStartMs = 0;
  static uint16_t settleFrames = 0;
  static bool offStateCleared = false;

  if (dvccResetReq) {
    dvccResetReq = false;
    if (dvccState == DVCC_UNTRUSTED) {
      dvccState = DVCC_WAITING;
      dvccUntrustReason = 0;
      settleStartMs = 0;
      settleFrames = 0;
      dvccClearDecodeState();
      queueConsoleMessage("DVCC: trust latch reset - authority must settle again before being followed");
    }
  }
  if (dvccCfgChanged) {
    // Clean decode state for a fresh authority. An UNTRUSTED latch deliberately survives: it clears
    // only via the reset button, the master toggle, or reboot.
    dvccCfgChanged = false;
    settleStartMs = 0;
    settleFrames = 0;
    dvccClearDecodeState();
  }

  if (dvccEn != 1) {
    dvccState = DVCC_OFF;
    dvccCvlV = dvccCclA = NAN;
    dvccUntrustReason = 0;  // master off/on is an approved latch-reset path
    settleStartMs = 0;
    settleFrames = 0;
    // Clear on the OFF transition only: CVL and CCL arrive in separate Victron frames, and per-tick
    // clearing would stop the UI from ever showing both before follow is enabled.
    if (!offStateCleared) {
      dvccClearDecodeState();
      offStateCleared = true;
    }
    return;
  }
  offStateCleared = false;

  bool newFrame = (dvccRxCount != lastSeenCount);
  lastSeenCount = dvccRxCount;
  bool silent = (dvccRxLastMs == 0) || ((uint32_t)(now - dvccRxLastMs) > (uint32_t)dvccSilenceS * 1000UL);

  if (dvccState == DVCC_UNTRUSTED) {
    dvccCvlV = dvccCclA = NAN;  // latched: local control until manual reset / master toggle / reboot
    return;
  }

  // Checked ahead of silence: a flapping authority that then goes quiet must still latch.
  if (dvccFlapLatch) {
    dvccFlapLatch = false;
    dvccState = DVCC_UNTRUSTED;
    dvccUntrustReason = 3;
    dvccUntrustVal = dvccFlapVal;
    dvccCvlV = dvccCclA = NAN;
    queueConsoleMessage("DVCC: authority CVL flapping - UNTRUSTED (local control; manual reset required)");
    return;
  }

  if (silent) {
    if (dvccState == DVCC_FOLLOWING) {
      queueConsoleMessageF("DVCC: authority silent >%ds - reverting to local targets", dvccSilenceS);
      dvccState = DVCC_STALE;
    } else if (dvccState != DVCC_STALE) {
      dvccState = DVCC_WAITING;
    }
    dvccCvlV = dvccCclA = NAN;
    settleStartMs = 0;
    settleFrames = 0;
    dvccClearDecodeState();  // held registers / sender lock / flap history must not resurface as "fresh" when frames return
    return;
  }

  // Validate every tick; one implausible value latches UNTRUSTED, never retried automatically.
  bool cvlOk = isnan(dvccRxCvl) || (dvccRxCvl >= dvccCvlMin && dvccRxCvl <= dvccCvlMax);
  bool cclOk = isnan(dvccRxCcl) || (dvccRxCcl >= 0.0f && dvccRxCcl <= DVCC_CCL_MAX_A);
  if (!cvlOk || !cclOk) {
    dvccState = DVCC_UNTRUSTED;
    dvccUntrustReason = !cvlOk ? 1 : 2;
    dvccUntrustVal = !cvlOk ? dvccRxCvl : dvccRxCcl;
    dvccCvlV = dvccCclA = NAN;
    queueConsoleMessageF("DVCC: implausible %s %.2f from authority - UNTRUSTED (local control; manual reset required)",
                         !cvlOk ? "CVL" : "CCL", dvccUntrustVal);
    return;
  }
  if (isnan(dvccRxCvl) && isnan(dvccRxCcl)) {
    dvccState = DVCC_WAITING;  // frames but no usable limit fields
    dvccCvlV = dvccCclA = NAN;
    // Stale settle progress here would promote the next usable limits to FOLLOWING on their
    // first frame, skipping the settling vet (spec: consecutive in-range updates required).
    settleStartMs = 0;
    settleFrames = 0;
    return;
  }

  if (dvccState != DVCC_FOLLOWING) {
    if (settleStartMs == 0) {
      settleStartMs = now;
      settleFrames = 0;
    }
    if (newFrame) settleFrames++;
    dvccState = DVCC_SETTLING;
    if ((uint32_t)(now - settleStartMs) >= (uint32_t)dvccSettleS * 1000UL && settleFrames >= DVCC_SETTLE_MIN_FRAMES) {
      dvccState = DVCC_FOLLOWING;
      char who[12];
      if (dvccRxSrcAddr == DVCC_ADDR_WIFI) snprintf(who, sizeof(who), "WiFi");
      else snprintf(who, sizeof(who), "addr %u", (unsigned)dvccRxSrcAddr);
      queueConsoleMessageF("DVCC: following authority (%s) CVL=%.2fV CCL=%.1fA (-1 = not sent)",
                           who, isnan(dvccRxCvl) ? -1.0f : dvccRxCvl, isnan(dvccRxCcl) ? -1.0f : dvccRxCcl);
    }
  }
  if (dvccState == DVCC_FOLLOWING) {
    dvccCvlV = dvccRxCvl;
    dvccCclA = dvccRxCcl;
    dvccCclAltBasis = dvccRxCclAltBasis;
  } else {
    dvccCvlV = dvccCclA = NAN;
  }
}

// ===== NMEA2000 transmit (producer) — spec: Working Markdown Docs/NMEA2K_TRANSMIT_SPEC.md =====

// Charging under a followed authority's limits reads as external control on both state PGNs, as a Wakespeed under BMS
// control does (Victron bench test 2026-12-08: vecan-dbus shows "External control" for it).
static bool n2kUnderExternalControl() {
  return dvccEn == 1 && dvccState == DVCC_FOLLOWING;
}

tN2kChargeState n2kChargeStateFromStage(uint8_t stage) {
  bool ext = n2kUnderExternalControl();
  switch (stage) {
    case CHARGE_STAGE_BULK: return ext ? N2kCS_Constant_VI : N2kCS_Bulk;
    case CHARGE_STAGE_ABSORPTION: return ext ? N2kCS_Constant_VI : N2kCS_Absorption;
    case CHARGE_STAGE_FLOAT: return ext ? N2kCS_Constant_VI : N2kCS_Float;
    case CHARGE_STAGE_MAINTAIN: return ext ? N2kCS_Constant_VI : N2kCS_Float;
    case CHARGE_STAGE_MANUAL:
    case CHARGE_STAGE_TARGET_V:
    case CHARGE_STAGE_COMMISSION: return N2kCS_Constant_VI;
    default: return N2kCS_Not_Charging;  // NONE, IDLE
  }
}

// 127750 operating state: the numbers a Victron GX shows as /State. Hub1 (0xFC) is the GX's "External control".
// No Fault mapping: SYS_MODE_FAULT also covers ordinary stops (shutdown ramp, commissioning rest), so it would lie.
tN2kConvMode n2kConvModeFromStage(uint8_t stage) {
  bool ext = n2kUnderExternalControl();
  switch (stage) {
    case CHARGE_STAGE_BULK: return ext ? N2kCICS_Hub1 : N2kCICS_Bulk;
    case CHARGE_STAGE_ABSORPTION: return ext ? N2kCICS_Hub1 : N2kCICS_Absorption;
    case CHARGE_STAGE_FLOAT:
    case CHARGE_STAGE_MAINTAIN: return ext ? N2kCICS_Hub1 : N2kCICS_Float;
    case CHARGE_STAGE_MANUAL:
    case CHARGE_STAGE_TARGET_V:
    case CHARGE_STAGE_COMMISSION: return N2kCICS_Hub1;
    default: return N2kCICS_Off;  // NONE, IDLE
  }
}

// Labelling only — both charger PGNs carry it; nothing in the control path reads it.
tN2kChargerMode n2kChargerModeSetting() {
  switch (n2kChgrMode) {
    case 1: return N2kCM_Primary;
    case 2: return N2kCM_Secondary;
    default: return N2kCM_Standalone;
  }
}

// Alarm-engine alternator temp (TempSource: OneWire vs thermistor; -99 = thermistor disconnected), NAN = unusable.
// The alarm's freshness (tempProbeFresh: 20 s running, 90 s at rest for the 60 s engine-off poll), so a sensor dying mid-run never transmits its last value forever.
float n2kAltTempF() {
  if (IgnoreTemperature || LimpHome) return NAN;   // running without the alternator temperature: nothing goes on the bus
  if (!tempProbeFresh((TempSource == 0) ? IDX_ALTERNATOR_TEMP : IDX_THERMISTOR_TEMP)) return NAN;
  if (TempSource == 0) return AlternatorTemperatureF;
  return (temperatureThermistor == -99) ? NAN : (float)temperatureThermistor;
}

// The rotor-resistance correction's alternator temperature (updateFieldDerateCeilings). In demo mode n2kAltTempF is the
// simulated boat's, so this is the real probe or thermistor, under the owner's own Ignore Temperature (demoEnter forces 0).
float fdAltTempF() {
  if (hardwarePresent == 1) return n2kAltTempF();
  if (demoRealIgnoreTemperature() || LimpHome) return NAN;
  const uint32_t ts = (TempSource == 0) ? g_fdAltProbeMs : g_fdThermMs;
  if (ts == 0 || (int32_t)(millis() - ts) > 20000) return NAN;   // tempProbeFresh's running window: the demo reads are at most 5 s apart, engine running or not
  if (TempSource == 0) return g_fdAltProbeF;
  return (g_fdThermF == -99) ? NAN : (float)g_fdThermF;
}

// Demo exit (demoExitBegin): the selected alternator source takes the real reading the demo took for the field driver, with
// its own stamp, when tempProbeFresh's rule passes it, so no simulated value is read after exit. Otherwise nothing changes.
void demoExitRealAltTemp() {
  const uint32_t win = g_engineRunning ? 20000UL : 90000UL;
  const uint32_t now = millis();
  if (TempSource == 0 && tempRoleSlot[TR_ALT] >= 0 && g_fdAltProbeMs != 0 && (int32_t)(now - g_fdAltProbeMs) <= (int32_t)win) {
    AlternatorTemperatureF = g_fdAltProbeF;
    dataTimestamps[IDX_ALTERNATOR_TEMP] = g_fdAltProbeMs;
  }
  if (TempSource == 1 && g_fdThermMs != 0 && (int32_t)(now - g_fdThermMs) <= (int32_t)win) {
    temperatureThermistor = g_fdThermF;
    dataTimestamps[IDX_THERMISTOR_TEMP] = g_fdThermMs;
  }
}

// Bus readings, NAN = not available: the n2kAltTempF rule — an ignored sensor, or any sensor under LimpHome, never goes out.
static float n2kAltVolts() { return (!LimpHome && !IgnoreBattV2 && battVFresh()) ? BatteryV : NAN; }   // ADS1115, alternator side
static float n2kBattVolts() { return (!LimpHome && !IgnoreBattVMain && ibvFresh()) ? getBatteryVoltage() : NAN; }
static float n2kAltAmps() { return (!LimpHome && !IgnoreAltCurrent && altAmpsFresh()) ? MeasuredAmps : NAN; }
static float n2kRpm() { return (!LimpHome && !IgnoreRPM) ? RPM : NAN; }
static inline double n2kOrNA(float v) { return isfinite(v) ? (double)v : N2kDoubleNA; }

// ===== RV-C producer — spec: Working Markdown Docs/RVC_TRANSMIT_SPEC.md =====
// RV-C shares the 250 kbps J1939 wire with N2K: DGNs are composed as tN2kMsg and go out via the same
// SendMsg and claimed address. Scalings: RV-C Table 5.3 (rev July 31, 2025). Not available = all-bits-1, never a number.

// Forces single-frame TX: DGNs 130816-131071 sit in the library's proprietary fast-packet range, which
// would split an 8-byte RV-C frame in two. IsFastPacket() is false for Priority >= 0x80, and N2ktoCanID()
// masks priority to 3 bits, so the wire still carries priority 6.
static void rvcBeginMsg(tN2kMsg &m, unsigned long dgn) {
  m.SetPGN(dgn);
  m.Priority = 6 | 0x80;
}

static inline uint16_t rvcVoltsU16(float v) {  // 0.050 V/bit, 0..3212.5 V
  if (!isfinite(v) || v < 0.0f || v > 3212.5f) return 0xFFFF;
  return (uint16_t)lroundf(v / 0.05f);
}
static inline uint16_t rvcAmpsU16(float a) {  // 0.05 A/bit, -1600..1612.5 A, 0 A = 7D00h
  if (!isfinite(a) || a < -1600.0f || a > 1612.5f) return 0xFFFF;
  return (uint16_t)lroundf(a / 0.05f + 32000.0f);
}
static inline uint32_t rvcAmpsU32(float a) {  // 0.001 A/bit, 0 A = 77359400h
  if (!isfinite(a) || a < -2000000.0f || a > 2221081.0f) return 0xFFFFFFFFUL;
  return (uint32_t)(llround((double)a * 1000.0) + 2000000000LL);
}
static inline uint16_t rvcTempU16(float c) {  // 0.03125 degC/bit, -273..1735 degC
  if (!isfinite(c) || c < -273.0f || c > 1735.0f) return 0xFFFF;
  return (uint16_t)lroundf((c + 273.0f) / 0.03125f);
}
static inline uint8_t rvcTempU8(float c) {  // 1 degC/bit, -40..210 degC
  if (!isfinite(c) || c < -40.0f || c > 210.0f) return 0xFF;
  return (uint8_t)lroundf(c + 40.0f);
}
static inline uint8_t rvcPctU8(float p) {  // 0.5 %/bit, 0..125 %
  if (!isfinite(p) || p < 0.0f || p > 125.0f) return 0xFF;
  return (uint8_t)lroundf(p / 0.5f);
}
static inline float rvcAltTempC() {
  float f = n2kAltTempF();
  return isfinite(f) ? (f - 32.0f) / 1.8f : NAN;
}

// RV-C charger operating state (spec Table 6.20.8b). Unlike the N2K map this has an explicit
// Disable state, so the master switch being off is distinguishable from "on but not charging".
static uint8_t rvcChargeState() {
  if (OnOff != 1) return 0;  // Disable
  switch (getChargeStageDisplayCode()) {
    case CHARGE_STAGE_BULK: return 2;
    case CHARGE_STAGE_ABSORPTION: return 3;
    case CHARGE_STAGE_FLOAT:
    case CHARGE_STAGE_MAINTAIN: return 6;
    case CHARGE_STAGE_MANUAL:
    case CHARGE_STAGE_TARGET_V:
    case CHARGE_STAGE_COMMISSION: return 7;  // constant voltage / current
    default: return 1;                       // Not charging (NONE, IDLE, protective cut)
  }
}

// CHARGER_STATUS_3 derating (spec Table 6.20.10b). The RV-C enum names only thermal, battery-temp and
// battery-voltage causes; other limiters report derating with reason 255. 10 (manual), 11 (min field floor,
// raises output) and 12 (zero-current command) are not derates. 11 wins only when no thermal/BMS/battery
// ceiling binds (ctrlLimiter order, 6_functions.ino), so a real derate cannot hide behind it.
static void rvcDeratingFromLimiter(uint8_t &derating, uint8_t &reason) {
  if (ctrlLimiter == 0 || ctrlLimiter == 10 || ctrlLimiter == 11 || ctrlLimiter == 12) { derating = 0; reason = 0; return; }
  derating = 1;
  switch (ctrlLimiter) {
    case 2:                     // thermal derate
    case 16: reason = 1; break; // field-drive heat ceiling -> High Internal Temperature
    case 3:                     // CV voltage loop
    case 9: reason = 3; break;  // BMS charge-voltage limit -> Battery Voltage
    default: reason = 0xFF; break;
  }
}

// Highest-severity active fault as an RV-C service point (SPN per spec 3.2.5.5). DSA 76 has no SPN table;
// ours is in RVC_TRANSMIT_SPEC.md §5 (MSB 1 = Charger-table points, MSB 2 = alternator-specific).
// Returns true when a fault is active; red = severe (charging stopped), else yellow.
static bool rvcActiveFault(uint8_t &msb, uint8_t &lsb, uint8_t &fmi, bool &red) {
  red = true;
  bool cut = gpio4IsLow;
  if (cut) {
    switch (g_fieldEventReason) {
      case REASON_FAST_OVERVOLTAGE:
      case REASON_INA_OVERVOLTAGE:
      case REASON_OV_TIER_LOW:
      case REASON_OV_TIER_MID:
      case REASON_LOCKOUT_ACTIVE:
        msb = 1; lsb = 0; fmi = 0; return true;  // DC voltage above normal range
      case REASON_VOLTAGE_IMPLAUSIBLE:
      case REASON_VOLTAGE_DISAGREE_CRITICAL:
      case REASON_VOLTAGE_SPIKE:
        msb = 1; lsb = 0; fmi = 2; return true;  // DC voltage erratic or invalid
      case REASON_HARD_OVERCURRENT:
        msb = 1; lsb = 1; fmi = 0; return true;  // DC current above normal range
      case REASON_CURRENT_STALE:
        msb = 1; lsb = 1; fmi = 9; return true;  // DC current not updating at proper rate
      case REASON_BATTERY_TOO_COLD:
        msb = 1; lsb = 2; fmi = 1; return true;  // battery temperature below normal range
      case REASON_BATTERY_TOO_HOT:
        msb = 1; lsb = 2; fmi = 0; return true;  // battery temperature above normal range
      case REASON_BATT_TEMP_LOST:
        msb = 1; lsb = 2; fmi = 9; return true;  // battery temperature not updating at proper rate
      case REASON_VOLTAGE_STALE:
      case REASON_VOLTAGE2_STALE:
        msb = 1; lsb = 0; fmi = 9; return true;  // DC voltage not updating at proper rate
      case REASON_TEMP_CRITICAL:
      case REASON_TEMP_WARNING:
      case REASON_TEMP_SUSTAINED:
        msb = 2; lsb = 0; fmi = 0; return true;  // alternator temperature above normal range
      case REASON_TEMP_STALE:
        msb = 2; lsb = 0; fmi = 9; return true;  // alternator temperature not updating
      case REASON_DIE_TEMP_LOST:
        msb = 2; lsb = 1; fmi = 9; return true;  // board (INA228 die) temperature not updating
      case REASON_TACH_IMPLAUSIBLE:
        msb = 2; lsb = 3; fmi = 2; return true;  // engine speed erratic or invalid
      case REASON_MULTI_SENSOR_FAULT:
        msb = 1; lsb = 0; fmi = 12; return true; // two or more required sensors gone: bad intelligent device or component
      default: break;                            // disabled / manual / low RPM / rest / solar / BMS / battery-temperature wait are not faults
    }
  }
  red = false;
  float tF = n2kAltTempF();
  if (TempAlarm > 0 && isfinite(tF) && tF > (float)TempAlarm) {
    msb = 2; lsb = 0; fmi = 15; return true;  // valid but above normal operating range, least severe
  }
  if (g_fieldEventReason == REASON_VOLTAGE_DISAGREE_WARNING) {
    msb = 1; lsb = 0; fmi = 2; return true;
  }
  return false;
}

// Brings the library's mode, transmit list and device instance in line with the settings. Boot calls it before Open(),
// which runs the claim; after that only Core 1 may call it (the NMEA2000 object is not thread-safe).
void n2kApplyNodeConfig(bool live) {
  static int appliedInst = -1;
  if (n2kDeviceInstance != appliedInst) {  // a NAME change re-sends the address claim by itself while the node is live
    NMEA2000.SetDeviceInformationInstances((unsigned char)(n2kDeviceInstance & 0x07),
                                           (unsigned char)((n2kDeviceInstance >> 3) & 0x1F));
    appliedInst = n2kDeviceInstance;
  }
  NMEA2000.ExtendTransmitMessages(n2kTxEnable == 1 ? N2kTransmitMessages : nullptr);  // never advertise N2K PGNs an RV-C-only node will not send
  bool want = (n2kTxEnable == 1 || rvcTxEnable == 1);  // RV-C rides the same node: one address claim, one mode
  if (want == n2kNodeActive) return;
  if (want) {
    NMEA2000.SetMode(tNMEA2000::N2km_ListenAndNode, n2kPreferredAddr);
    n2kSrcAddrLive = n2kPreferredAddr;
    if (live) {
      NMEA2000.Restart();  // starts the address claim; at boot Open() does it
      queueConsoleMessageF("NMEA2000: joining the bus, claiming address %d", (int)n2kPreferredAddr);
    }
  } else {
    if (n2kSrcAddrLive >= 0 && n2kSrcAddrLive <= 251) n2kPreferredAddr = (uint8_t)n2kSrcAddrLive;
    NMEA2000.SetMode(tNMEA2000::N2km_ListenOnly, n2kPreferredAddr);
    n2kSrcAddrLive = -1;
    if (live) queueConsoleMessage("NMEA2000: left the bus, listening only");
  }
  n2kNodeActive = want;
}

// SendMsg also returns true for frames the _xeng driver dropped because its controller was not running (bus-off,
// recovery, hold-off); those show as a rise in txDroppedOff during the call and count as dropped, not sent.
static bool n2kSendCounted(const tN2kMsg &m) {
  const uint32_t off0 = tNMEA2000_esp32::BusStats.txDroppedOff;
  const bool ok = NMEA2000.SendMsg(m) && tNMEA2000_esp32::BusStats.txDroppedOff == off0;
  if (ok) n2kTxCount++;
  else n2kTxDropCount++;
  return ok;
}

// At most one PGN per pass (rotating scan). The _xeng driver never blocks: refused frames go to the library's
// retry ring, and frames sent while its controller is not running drop (both counted). Missing sources publish NA;
// the single-value 130312 is skipped instead.
void nmea2kTransmitTick() {
  static bool n2kCfgInfoSent = false, n2kCfgInfoArmed = false, n2kInstDescPending = false;
  static uint32_t n2kCfgInfoAtMs = 0;
  static bool n2kClaimReqSent = false, n2kClaimReqArmed = false;
  static uint32_t n2kClaimReqAtMs = 0;
  // A GX or display wrote installation description 1 / 2 (126208; a GX shows field 1 as the CustomName). Persisted
  // at field-off like the address; printable ASCII only, since the text rides the cloud settings JSON.
  if (NMEA2000.ReadResetInstallationDescriptionChanged()) n2kInstDescPending = true;
  if (n2kInstDescPending && fieldCutSettled(2000)) {
    char raw[Max_N2kConfigurationInfoField_len], clean[Max_N2kConfigurationInfoField_len];
    NMEA2000.GetInstallationDescription1(raw, sizeof(raw));
    dvccCopyPlainText(clean, sizeof(clean), raw);
    settingWrite(NK_n2kInstDesc1, clean);
    NMEA2000.GetInstallationDescription2(raw, sizeof(raw));
    dvccCopyPlainText(clean, sizeof(clean), raw);
    settingWrite(NK_n2kInstDesc2, clean);
    n2kInstDescPending = false;
  }
  if (n2kTxEnable != 1 && rvcTxEnable != 1) {
    n2kCfgInfoSent = n2kCfgInfoArmed = false;
    n2kClaimReqSent = n2kClaimReqArmed = false;
    return;
  }

  // Persist a claim/renegotiation result. NVS write is deferred to field-off (no flash in the
  // control path); claims normally complete at boot with the field down anyway.
  if (NMEA2000.ReadResetAddressChanged()) {
    n2kSrcAddrLive = NMEA2000.GetN2kSource();
    n2kAddrPending = (uint8_t)n2kSrcAddrLive;
    if (n2kSrcAddrLive <= 251) n2kPreferredAddr = (uint8_t)n2kSrcAddrLive;  // 254 = lost the claim; keep the last good one
    n2kCfgInfoSent = false;
    n2kClaimReqSent = false;
  }
  // 126998 is on-request only; broadcast it once per join (2 s after a valid claim) in case a GX never asks.
  if (n2kTxEnable != 1 || !n2kNodeActive || NMEA2000.GetN2kSource() > 251) {
    n2kCfgInfoSent = false;
    n2kCfgInfoArmed = false;
  } else if (!n2kCfgInfoSent) {
    if (!n2kCfgInfoArmed) {
      n2kCfgInfoArmed = true;
      n2kCfgInfoAtMs = millis();
    } else if (millis() - n2kCfgInfoAtMs >= 2000UL) {
      NMEA2000.SendConfigurationInformation();  // a refused send stays pending inside the library, which retries it
      n2kCfgInfoSent = true;
    }
  }
  // Every node re-sends its address claim (60928) on this one request per join: claims made before this node joined are
  // otherwise never heard, and the DVCC sender filter (dvccVicForeign) can refuse only a node whose claim it has heard.
  if (n2kTxEnable != 1 || !n2kNodeActive || NMEA2000.GetN2kSource() > 251) {
    n2kClaimReqSent = false;
    n2kClaimReqArmed = false;
  } else if (!n2kClaimReqSent) {
    if (!n2kClaimReqArmed) {
      n2kClaimReqArmed = true;
      n2kClaimReqAtMs = millis();
    } else if (millis() - n2kClaimReqAtMs >= 1000UL) {
      tN2kMsg claimReq;
      SetN2kPGN59904(claimReq, 0xFF, 60928UL);
      if (n2kSendCounted(claimReq)) {
        n2kClaimReqSent = true;
        return;
      }
      n2kClaimReqAtMs = millis();  // refused or dropped: retry in 1 s, not on every pass
    }
  }
  if (n2kAddrPending != 255 && fieldCutSettled(2000)) {   // settled like the other field-off writers, not the raw cut flag
    settingWrite(NK_n2kSrcAddr, String((int)n2kAddrPending).c_str());
    n2kAddrPending = 255;
  }
  // Answers to a GX's DVCC handshake (spec §20) go ahead of the scheduled PGNs, still one frame per pass
  if (n2kTxEnable == 1 && n2kNodeActive && NMEA2000.GetN2kSource() <= 251) {
    tN2kMsg vregMsg;
    if (dvccVicTxCompose(vregMsg)) {
      n2kSendCounted(vregMsg);
      return;
    }
  }

  enum : uint8_t { SLOT_BATT = 0,
                   SLOT_BATT_DC,
                   SLOT_ALT,
                   SLOT_ALT_DC,
                   SLOT_TEMP,
                   SLOT_TEMP_EXTRA,
                   SLOT_CHGR,
                   SLOT_CHGRCFG,
                   SLOT_ENG_RAPID,
                   SLOT_ENG_DYN,
                   SLOT_BATTCFG,
                   SLOT_CONV,          // 127750 converter status: charge state in the numbers a GX uses for /State
                   SLOT_RVC_CHGR,      // ---- RV-C family below this line (see the master gate in the scan) ----
                   SLOT_RVC_CHGR2,
                   SLOT_RVC_CHGR3,
                   SLOT_RVC_CHGRCFG,
                   SLOT_RVC_DC1,
                   SLOT_RVC_DC2,
                   SLOT_RVC_DC3,
                   SLOT_RVC_DM,
                   SLOT_N };
  // ms. N2K slots use the NMEA-recommended rates; RV-C slots use its "normal broadcast gap"
  // (spec 6.20.8a/6.20.9a/6.20.10a/6.5.2a-6.5.4a). DM_RV re-arms to 1000 ms while faulted.
  static const uint32_t ivl[SLOT_N] = { 1500, 1500, 1500, 1500, 2000, 2000, 1500, 1500, 100, 500, 15000, 1500,
                                        5000, 500, 500, 5000, 500, 500, 500, 5000 };
  static uint32_t nextDue[SLOT_N];
  static bool seeded = false;
  // Per-stream SIDs: each 127508+127506 pair shares one (ties the pair to the same sample set)
  // and each stream bumps its own, so disabling one stream can't freeze another's SID.
  static uint8_t sidBatt = 0, sidAlt = 0, sidTemp = 0, sidTempExtra = 0, sidConv = 0;
  static uint8_t rr = 0;
  static tN2kChargeState lastChgState = N2kCS_Unavailable;
  static tN2kConvMode lastConvState = N2kCICS_NotAvailable;
  static uint8_t lastRvcState = 0xFF;
  uint32_t now = millis();
  if (!seeded) {  // stagger initial phases so the 1500ms PGNs never bunch into one pass
    seeded = true;
    for (uint8_t i = 0; i < SLOT_N; i++) nextDue[i] = now + 500 + 200 * i;
  }

  // Charge-stage change sends 127507 promptly instead of waiting out its interval
  if (n2kTxEnable == 1 && n2kChgrEnable == 1 && n2kChargeStateFromStage(getChargeStageDisplayCode()) != lastChgState && (int32_t)(now - nextDue[SLOT_CHGR]) < 0) {
    nextDue[SLOT_CHGR] = now;
  }
  if (n2kTxEnable == 1 && n2kConvStatEnable == 1 && n2kConvModeFromStage(getChargeStageDisplayCode()) != lastConvState && (int32_t)(now - nextDue[SLOT_CONV]) < 0) {
    nextDue[SLOT_CONV] = now;
  }
  // Same idea on the RV-C side: CHARGER_STATUS is "5000 ms or on change" (spec 6.20.8a)
  if (rvcTxEnable == 1 && rvcChgrEnable == 1 && rvcChargeState() != lastRvcState && (int32_t)(now - nextDue[SLOT_RVC_CHGR]) < 0) {
    nextDue[SLOT_RVC_CHGR] = now;
  }

  for (uint8_t k = 0; k < SLOT_N; k++) {
    uint8_t s = (rr + k) % SLOT_N;
    if ((int32_t)(now - nextDue[s]) < 0) continue;
    nextDue[s] = now + ivl[s];
    // Family master gate. The per-DGN toggles inside each case are subordinate to it, and the
    // schedule is advanced first so a disabled family cannot re-arm every pass.
    if ((s >= SLOT_RVC_CHGR) ? (rvcTxEnable != 1) : (n2kTxEnable != 1)) continue;

    tN2kMsg N2kMsg;
    bool composed = false;
    switch (s) {
      case SLOT_BATT:
        if (n2kBattEnable == 1) {
          sidBatt = (uint8_t)((sidBatt + 1) % 253);
          // Battery temperature: the BATT probe only — never a re-broadcast network value
          bool battProbeOk = !LimpHome && battTempProbeEnable == 1 && tempProbeFresh(IDX_BATT_TEMP_PROBE) && isfinite(BatteryTempProbeF);
          SetN2kDCBatStatus(N2kMsg, (unsigned char)n2kBattInstance,
                            n2kOrNA(n2kBattVolts()),
                            (!LimpHome && HAS_BATT_SHUNT && dataTimestamps[IDX_BCUR] != 0 && (uint32_t)(millis() - dataTimestamps[IDX_BCUR]) <= 2500UL) ? (double)Bcur : N2kDoubleNA,
                            battProbeOk ? FToKelvin(BatteryTempProbeF) : N2kDoubleNA,
                            sidBatt);
          composed = true;
        }
        break;
      case SLOT_BATT_DC:
        if (n2kBattEnable == 1) {
          SetN2kDCStatus(N2kMsg, sidBatt, (unsigned char)n2kBattInstance, N2kDCt_Battery,
                         // never echo an NMEA 2000 monitor's own SoC back onto its bus; a VE.Direct monitor's is bridged.
                         // The regulator's own count comes off its shunt, which Limp Home ignores like every sensor.
                         (socInfoAvailable && socShownOk() && BattMonSrc != 1 && (BattMonSrc != 0 || !LimpHome))
                           ? (unsigned char)(socShownX100() / 100) : N2kUInt8NA,
                         N2kUInt8NA, N2kDoubleNA, N2kDoubleNA, N2kDoubleNA);
          composed = true;
        }
        break;
      case SLOT_ALT:
        if (n2kAltEnable == 1) {
          float tF = n2kAltTempF();
          sidAlt = (uint8_t)((sidAlt + 1) % 253);
          SetN2kDCBatStatus(N2kMsg, (unsigned char)n2kAltInstance,
                            n2kOrNA(n2kAltVolts()),
                            n2kOrNA(n2kAltAmps()),
                            isfinite(tF) ? FToKelvin(tF) : N2kDoubleNA, sidAlt);
          composed = true;
        }
        break;
      case SLOT_ALT_DC:
        if (n2kAltEnable == 1) {
          SetN2kDCStatus(N2kMsg, sidAlt, (unsigned char)n2kAltInstance, N2kDCt_Alternator,
                         N2kUInt8NA, N2kUInt8NA, N2kDoubleNA, N2kDoubleNA, N2kDoubleNA);
          composed = true;
        }
        break;
      case SLOT_TEMP:
        if (n2kAltTempEnable == 1) {
          float tF = n2kAltTempF();
          if (isfinite(tF)) {  // skipped entirely while the sensor is dead — MFD data-lost alarms own that case
            sidTemp = (uint8_t)((sidTemp + 1) % 253);
            SetN2kTemperature(N2kMsg, sidTemp, (unsigned char)n2kTempInstance, (tN2kTempSource)n2kTempSource,
                              FToKelvin(tF), N2kDoubleNA);
            composed = true;
          }
        }
        break;
      case SLOT_TEMP_EXTRA:
        if (n2kExtraTempEnable == 1) {
          if (tempProbeFresh(IDX_EXTRA_TEMP) && isfinite(ExtraTempF)) {  // skipped entirely while the probe is dead, as SLOT_TEMP
            sidTempExtra = (uint8_t)((sidTempExtra + 1) % 253);
            SetN2kTemperature(N2kMsg, sidTempExtra, (unsigned char)n2kExtraTempInstance, (tN2kTempSource)n2kExtraTempSource,
                              FToKelvin(ExtraTempF), N2kDoubleNA);
            composed = true;
          }
        }
        break;
      case SLOT_CHGR:
        if (n2kChgrEnable == 1) {
          lastChgState = n2kChargeStateFromStage(getChargeStageDisplayCode());
          SetN2kChargerStatus(N2kMsg, (unsigned char)n2kChgrInstance, (unsigned char)n2kBattInstance,
                              lastChgState, n2kChargerModeSetting(),
                              (OnOff == 1) ? N2kOnOff_On : N2kOnOff_Off);
          composed = true;
        }
        break;
      case SLOT_CHGRCFG:
        if (n2kChgrCfgEnable == 1) {
          // ChargeCurrentLimit is the field the one integrated alternator regulator (Wakespeed,
          // venus#779) puts field drive % in — 1 %/bit, so it is the whole carrier for the number.
          unsigned char fieldPct = isfinite(dutyCycle) ? (unsigned char)lroundf(constrain(dutyCycle, 0.0f, 100.0f))
                                                       : N2kUInt8NA;
          SetN2kChargerConf(N2kMsg, (unsigned char)n2kChgrInstance, (unsigned char)n2kBattInstance,
                            (OnOff == 1) ? N2kOnOff_On : N2kOnOff_Off, fieldPct,
                            N2kCA_3State, n2kChargerModeSetting(), N2kBT_NotAvailable,
                            N2kOnOff_Off, N2kOnOff_Off, 0);
          composed = true;
        }
        break;
      case SLOT_ENG_RAPID:
        if (n2kEngRpmEnable == 1) {
          SetN2kEngineParamRapid(N2kMsg, (unsigned char)n2kEngInstance, n2kOrNA(n2kRpm()));
          composed = true;
        }
        break;
      case SLOT_ENG_DYN:
        if (n2kEngDynEnable == 1) {
          tN2kEngineDiscreteStatus1 s1 = 0;
          if (n2kEngBitsEnable == 1) {
            // Over Temperature: HARD over-temp field cut or the user's high-temp alarm point —
            // deliberately never the thermal derate (output reduction is normal operation).
            bool hardTempCut = gpio4IsLow && (g_fieldEventReason == REASON_TEMP_CRITICAL || g_fieldEventReason == REASON_TEMP_WARNING || g_fieldEventReason == REASON_TEMP_SUSTAINED);
            float tF = n2kAltTempF();
            if (hardTempCut || (TempAlarm > 0 && isfinite(tF) && tF > TempAlarm)) s1.Bits.OverTemperature = 1;
            float v = 0.0f;
            // same trusted reading and class-scaled disconnected-sensor floor as CheckAlarms
            if (alarmBatteryVoltage(v) && VoltageAlarmLow > 0 && v < VoltageAlarmLow && v > 8.0f * SYSTEM_VOLTAGE_CLASS / 12.0f) s1.Bits.LowSystemVoltage = 1;
            // Charge Indicator: protective fault cut (same set as JS FIELD_FAULT_REASONS, never a deliberate
            // state) while RPM would otherwise allow field.
            // An ignored tach hands "engine running" to the ignition, as the control tick does; Limp Home has neither.
            bool faultCut = gpio4IsLow && fieldReasonIsFault((FieldEventReason)g_fieldEventReason);
            const float rpm = n2kRpm();
            const bool engineAllowsField = isnan(rpm) ? (IgnoreRPM && !LimpHome && Ignition == 1) : (rpm > MinRPMForField);
            if (faultCut && engineAllowsField) s1.Bits.ChargeIndicator = 1;
          }
          SetN2kEngineDynamicParam(N2kMsg, (unsigned char)n2kEngInstance, N2kDoubleNA, N2kDoubleNA, N2kDoubleNA,
                                   n2kOrNA(n2kAltVolts()), N2kDoubleNA, N2kDoubleNA, N2kDoubleNA, N2kDoubleNA,
                                   N2kInt8NA, N2kInt8NA, s1, 0);
          composed = true;
        }
        break;
      case SLOT_BATTCFG:
        if (n2kBattCfgEnable == 1) {
          tN2kBatType bt = N2kDCbt_Flooded;
          tN2kBatChem bc = N2kDCbc_LeadAcid;
          if (strcasecmp(BATTERY_TYPE, "lifepo4") == 0) bc = N2kDCbc_LiIon;
          else if (strcasecmp(BATTERY_TYPE, "agm") == 0) bt = N2kDCbt_AGM;
          else if (strcasecmp(BATTERY_TYPE, "gel") == 0) bt = N2kDCbt_Gel;
          tN2kBatNomVolt nv = (SYSTEM_VOLTAGE_CLASS == 12) ? N2kDCbnv_12v
                              : (SYSTEM_VOLTAGE_CLASS == 24) ? N2kDCbnv_24v
                              : (SYSTEM_VOLTAGE_CLASS == 48) ? N2kDCbnv_48v
                                                             : (tN2kBatNomVolt)0x0F;  // no 36V code in the 4-bit field — NA
          SetN2kBatConf(N2kMsg, (unsigned char)n2kBattInstance, bt,
                        (bt == N2kDCbt_Flooded && bc == N2kDCbc_LeadAcid) ? N2kDCES_Yes : N2kDCES_No,
                        nv, bc, AhToCoulomb((double)BatteryCapacity_Ah), N2kInt8NA,
                        PeukertExponent_scaled / 100.0, (int8_t)(ChargeEfficiency_scaled / 10));
          composed = true;
        }
        break;
      case SLOT_CONV:
        if (n2kConvStatEnable == 1) {
          lastConvState = n2kConvModeFromStage(getChargeStageDisplayCode());
          sidConv = (uint8_t)((sidConv + 1) % 253);
          // N2kTS_NotAvailable, never N2kTS_High: the library gives both the value 3.
          SetN2kPGN127750(N2kMsg, sidConv, (unsigned char)n2kChgrInstance, lastConvState,
                          N2kTS_NotAvailable, N2kOS_NotAvailable, N2kDCVS_NotAvailable, N2kRP_NotAvailable);
          composed = true;
        }
        break;

      // ---- RV-C ----------------------------------------------------------------------------
      case SLOT_RVC_CHGR:  // CHARGER_STATUS 1FFC7h — what we are TRYING to deliver
        if (rvcChgrEnable == 1) {
          lastRvcState = rvcChargeState();
          float pctMax = (AlternatorNominalAmps > 0 && isfinite(uTargetAmps))
                           ? (100.0f * uTargetAmps / (float)AlternatorNominalAmps) : NAN;
          rvcBeginMsg(N2kMsg, 0x1FFC7UL);
          N2kMsg.AddByte((unsigned char)rvcChgrInstance);
          N2kMsg.Add2ByteUInt(rvcVoltsU16(ChargingVoltageTarget));
          N2kMsg.Add2ByteUInt(rvcAmpsU16(uTargetAmps));
          N2kMsg.AddByte(rvcPctU8(pctMax));
          N2kMsg.AddByte(lastRvcState);
          // b7: default state on power-up (OnOff persists, so it is the same bit), auto-recharge
          // enabled (we re-enter bulk on our own), force-charge never commanded by us.
          N2kMsg.AddByte((unsigned char)(((OnOff == 1) ? 0x01 : 0x00) | 0x04));
          composed = true;
        }
        break;
      case SLOT_RVC_CHGR2:  // CHARGER_STATUS_2 1FEA3h — what we are actually MEASURING
        if (rvcChgrEnable == 1) {
          rvcBeginMsg(N2kMsg, 0x1FEA3UL);
          N2kMsg.AddByte((unsigned char)rvcChgrInstance);
          N2kMsg.AddByte((unsigned char)rvcDcInstance);
          N2kMsg.AddByte((unsigned char)rvcDevPriority);
          N2kMsg.Add2ByteUInt(rvcVoltsU16(n2kAltVolts()));      // measured at the charger = alternator side
          N2kMsg.Add2ByteUInt(rvcAmpsU16(n2kAltAmps()));   // delivered by the charger
          N2kMsg.AddByte(rvcTempU8(rvcAltTempC()));        // the charging element's own temperature
          composed = true;
        }
        break;
      case SLOT_RVC_CHGR3:  // CHARGER_STATUS_3 1FDCAh — derating state, the only standard limit-reason carrier
        if (rvcChgrEnable == 1) {
          uint8_t derating = 0, reason = 0;
          rvcDeratingFromLimiter(derating, reason);
          rvcBeginMsg(N2kMsg, 0x1FDCAUL);
          N2kMsg.AddByte((unsigned char)rvcChgrInstance);
          N2kMsg.AddByte((unsigned char)(derating | 0xFC));  // bits 2-7 undefined -> leave at 1s
          N2kMsg.AddByte(reason);
          for (uint8_t i = 0; i < 5; i++) N2kMsg.AddByte(0xFF);  // bytes 3-7 undefined by the spec
          composed = true;
        }
        break;
      case SLOT_RVC_CHGRCFG:  // CHARGER_CONFIGURATION_STATUS 1FFC6h
        if (rvcChgrEnable == 1) {
          uint8_t bt = 0x0F;  // 4-bit field, all 1s = unknown
          if (strcasecmp(BATTERY_TYPE, "lead_acid") == 0) bt = 0;
          else if (strcasecmp(BATTERY_TYPE, "gel") == 0) bt = 1;
          else if (strcasecmp(BATTERY_TYPE, "agm") == 0) bt = 2;
          else if (strcasecmp(BATTERY_TYPE, "lifepo4") == 0) bt = 3;
          rvcBeginMsg(N2kMsg, 0x1FFC6UL);
          N2kMsg.AddByte((unsigned char)rvcChgrInstance);
          N2kMsg.AddByte(2);  // charging algorithm: 3-stage (matches the N2K N2kCA_3State we publish)
          N2kMsg.AddByte((unsigned char)constrain(n2kChgrMode, 0, 2));  // 0 stand-alone / 1 primary / 2 secondary — same label setting both stacks use
          // b3: no battery temperature sensor in use (00b); AC installation line not applicable to
          // an alternator (11b = no value); battery type in the upper nibble.
          N2kMsg.AddByte((unsigned char)(0x00 | (0x03 << 2) | (bt << 4)));
          N2kMsg.Add2ByteUInt((uint16_t)constrain(BatteryCapacity_Ah, 0, 65530));
          N2kMsg.Add2ByteUInt(rvcAmpsU16((float)AlternatorNominalAmps));
          composed = true;
        }
        break;
      case SLOT_RVC_DC1:  // DC_SOURCE_STATUS_1 1FFFDh — the alternator as its own DC source
        if (rvcDcEnable == 1) {
          rvcBeginMsg(N2kMsg, 0x1FFFDUL);
          N2kMsg.AddByte((unsigned char)rvcDcInstance);
          N2kMsg.AddByte((unsigned char)rvcDevPriority);
          N2kMsg.Add2ByteUInt(rvcVoltsU16(n2kAltVolts()));
          // Spec 6.5.2b: positive = current FROM the source, so alternator output needs no sign flip.
          N2kMsg.Add4ByteUInt(rvcAmpsU32(n2kAltAmps()));
          composed = true;
        }
        break;
      case SLOT_RVC_DC2:  // DC_SOURCE_STATUS_2 1FFFCh
        if (rvcDcEnable == 1) {
          rvcBeginMsg(N2kMsg, 0x1FFFCUL);
          N2kMsg.AddByte((unsigned char)rvcDcInstance);
          N2kMsg.AddByte((unsigned char)rvcDevPriority);
          N2kMsg.Add2ByteUInt(rvcTempU16(rvcAltTempC()));
          N2kMsg.AddByte(0xFF);        // state of charge: meaningless for an alternator
          N2kMsg.Add2ByteUInt(0xFFFF); // time remaining: likewise
          N2kMsg.AddByte(0xFF);        // time-remaining interpretation: no value
          composed = true;
        }
        break;
      case SLOT_RVC_DC3:  // DC_SOURCE_STATUS_3 1FFFBh
        if (rvcDcEnable == 1) {
          rvcBeginMsg(N2kMsg, 0x1FFFBUL);
          N2kMsg.AddByte((unsigned char)rvcDcInstance);
          N2kMsg.AddByte((unsigned char)rvcDevPriority);
          N2kMsg.AddByte(0xFF);         // state of health: a battery datum
          N2kMsg.Add2ByteUInt(0xFFFF);  // capacity remaining: a battery datum
          N2kMsg.AddByte(0xFF);         // relative capacity: a battery datum
          // AC RMS ripple: not available BY MEASUREMENT. Do not re-add from the INA228: its averaging nulls
          // rectifier ripple while control activity puts 15-70 mV in the same number (CAN_UPGRADES.md item 2).
          // Needs an AC-coupled tap on an ADC1 channel, a board revision.
          N2kMsg.Add2ByteUInt(0xFFFF);
          composed = true;
        }
        break;
      case SLOT_RVC_DM:  // DM_RV 1FECAh — operating status + the one active fault
        if (rvcFaultEnable == 1) {
          uint8_t msb = 0, lsb = 0, fmi = 31;  // 31 = failure mode not available
          bool red = false;
          bool faulted = rvcActiveFault(msb, lsb, fmi, red);
          nextDue[s] = now + (faulted ? 1000UL : 5000UL);  // spec 3.2.5.1a: faster while a fault stands
          uint8_t op = 0;  // 00b OFF + 00b standby = disabled and not operating
          if (OnOff == 1) op = gpio4IsLow ? 0x01 : 0x05;  // ON+standby (waiting) vs ON+active
          if (faulted) op |= red ? 0x40 : 0x10;           // bits 6-7 red lamp, bits 4-5 yellow lamp
          rvcBeginMsg(N2kMsg, 0x1FECAUL);
          N2kMsg.AddByte(op);
          N2kMsg.AddByte(76);   // DSA: Charge Controller (spec Table 6.2.6c) — see RVC_TRANSMIT_SPEC.md §5
          N2kMsg.AddByte(msb);  // SPN MSB
          N2kMsg.AddByte((unsigned char)(msb ? rvcChgrInstance : 0));  // ISB = instance for node-specific SPNs, 0 for standard ones
          N2kMsg.AddByte((unsigned char)((lsb << 5) | (fmi & 0x1F)));
          N2kMsg.AddByte(0xFF);  // occurrence count not available (7Fh) + reserved bit 7 always 1
          N2kMsg.AddByte(0xFF);  // no DSA extension defined for this product
          N2kMsg.AddByte(0xFF);  // bank select not applicable
          composed = true;
        }
        break;
    }
    if (composed) {
      n2kSendCounted(N2kMsg);
      rr = (uint8_t)((s + 1) % SLOT_N);
      break;  // one PGN per pass — the TX cost never stacks inside a control tick
    }
    // disabled or skipped slot: interval already advanced, keep scanning so it can't starve the others
  }
}

// The VE.Direct device's SER# as a 31-bit FNV-1a hash (0 = none read): the GX bridge drops a solar charger it also sees
// whose /Serial hashes the same, so an MPPT wired to both is counted once (CSV4 flowSolarSer)
static uint32_t veSerHash = 0;

void ReadVEData() {
  if (VeData != 1) {
    return;
  }
  static unsigned long lastVEDataRead = 0;
  static unsigned long lastSolarEnergyUpdate = 0;
  const unsigned long VE_DATA_INTERVAL = 2000;

  unsigned long currentTime = millis();

  if (currentTime - lastVEDataRead <= VE_DATA_INTERVAL) {
    return;
  }

  int start1 = micros();
  bool dataReceived = false;
  float solarPower_W = 0.0f;

  // Drain budget must exceed worst-case arrival between 2 s ticks (BMV ~900 B/s -> ~1800 B)
  // or the stream starves and most frames fail checksum.
  int veDrainBudget = 2048;
  uint32_t veFramesBefore = myve.frameCounter;
  // The library never drops a field from its table: blank every value so only fields in a frame completed during this drain read back.
  for (int i = 0; i < myve.veEnd; i++) myve.veValue[i][0] = '\0';
  while (veDrainBudget-- > 0 && Serial1.available()) {
    myve.rxData(Serial1.read());  // corrupted-frame frameIndex clamp is in the _xeng fork (textRxEvent)
    yield();
  }
  // Only on a NEW checksum-valid frame: the table keeps stale values forever, so marking fresh without
  // one defeats IS_STALE and integrates phantom solar power.
  if (myve.frameCounter != veFramesBefore) {
    for (int i = 0; i < myve.veEnd; i++) {
      if (myve.veValue[i][0] == '\0') continue;  // not in this drain's frames
      if (strcmp(myve.veName[i], "V") == 0) {
        float newVoltage = (atof(myve.veValue[i]) / 1000);
        if (newVoltage > 0 && newVoltage < 100) {  // Sanity check
          VictronVoltage = newVoltage;
          MARK_FRESH(IDX_VICTRON_VOLTAGE);
          dataReceived = true;
        }
      }
      if (strcmp(myve.veName[i], "I") == 0) {
        float newCurrent = (atof(myve.veValue[i]) / 1000);
        if (newCurrent > -1000 && newCurrent < 1000) {  // Sanity check
          VictronCurrent = newCurrent;
          MARK_FRESH(IDX_VICTRON_CURRENT);
          dataReceived = true;
        }
      }
      if (strcmp(myve.veName[i], "PPV") == 0) {
        solarPower_W = atof(myve.veValue[i]);             // PPV is already in Watts
        if (solarPower_W >= 0 && solarPower_W < 10000) {  // Sanity check (0-10kW)
          dataReceived = true;
          VictronSolarPower_W = solarPower_W;             // expose live for dashboard + leaderboard
          MARK_FRESH(IDX_VICTRON_SOLAR);
          if (solarPower_W > solar_power_max_alltime_w) solar_power_max_alltime_w = solarPower_W;  // leaderboard: peak solar power
        } else {
          solarPower_W = 0.0f;
        }
      }
      if (strcmp(myve.veName[i], "VPV") == 0) {
        float vpv = atof(myve.veValue[i]) / 1000.0f;      // VPV is in mV -> V
        if (vpv >= 0 && vpv < 400) {                      // Sanity check (0-400V panel array)
          VictronSolarVoltage_V = vpv;
          dataReceived = true;
        }
      }
      // MPPT status + daily-yield fields (all free from the same VE.Direct frame)
      if (strcmp(myve.veName[i], "CS") == 0)   { VictronChargeState = atoi(myve.veValue[i]); dataReceived = true; }
      if (strcmp(myve.veName[i], "MPPT") == 0) { VictronMPPTMode    = atoi(myve.veValue[i]); dataReceived = true; }
      if (strcmp(myve.veName[i], "ERR") == 0)  { VictronError       = atoi(myve.veValue[i]); dataReceived = true; }
      if (strcmp(myve.veName[i], "H20") == 0)  { VictronYieldToday_kWh     = atof(myve.veValue[i]) / 100.0f; dataReceived = true; }  // 0.01 kWh units
      if (strcmp(myve.veName[i], "H21") == 0)  { VictronMaxPowerToday_W    = atof(myve.veValue[i]);          dataReceived = true; }
      if (strcmp(myve.veName[i], "H22") == 0)  { VictronYieldYesterday_kWh = atof(myve.veValue[i]) / 100.0f; dataReceived = true; }  // 0.01 kWh units
      if (strcmp(myve.veName[i], "H23") == 0)  { VictronMaxPowerYesterday_W = atof(myve.veValue[i]);         dataReceived = true; }
      // Sent only by a battery monitor (BMV / SmartShunt), so its presence is what lets VE.Direct current drive charge-stage
      // decisions: an MPPT's "I" is its own output. Per mille; "---" while the monitor is unsynchronized.
      if (strcmp(myve.veName[i], "SOC") == 0) {
        const char *s = myve.veValue[i];
        const float pm = (s[0] >= '0' && s[0] <= '9') ? atof(s) : -1.0f;
        VictronSoc = (pm >= 0.0f && pm <= 1000.0f) ? pm / 10.0f : NAN;
        MARK_FRESH(IDX_VE_SOC);
        dataReceived = true;
      }
      // Battery temperature (degC), present only on a BMV / SmartShunt with a temperature sensor -> batteryTempF() source 3
      if (strcmp(myve.veName[i], "T") == 0) {
        const char *s = myve.veValue[i];
        const char d = (s[0] == '-') ? s[1] : s[0];  // the SOC digit guard, allowing a sign: "---" would atof to 0 C
        const float tC = (d >= '0' && d <= '9') ? atof(s) : NAN;
        if (tC >= -40.0f && tC <= 100.0f) {
          VictronBattTempF = tC * 1.8f + 32.0f;
          MARK_FRESH(IDX_VE_BATT_TEMP);
        }
      }
      if (strcmp(myve.veName[i], "SER#") == 0) {
        uint32_t h = 2166136261u;
        for (const char *s = myve.veValue[i]; *s; s++) {
          if (*s == ' ' || *s == '\r' || *s == '\n') continue;
          h = (h ^ (uint8_t)*s) * 16777619u;
        }
        h &= 0x7FFFFFFFu;
        veSerHash = h ? h : 1u;
      }
    }
  }

  // Panel current derived from power / voltage (VE.Direct MPPTs report PPV + VPV, not panel A)
  VictronSolarCurrent_A = (VictronSolarVoltage_V > 1.0f) ? (VictronSolarPower_W / VictronSolarVoltage_V) : 0.0f;

  if (dataReceived && lastSolarEnergyUpdate > 0) {
    unsigned long elapsedMillis = currentTime - lastSolarEnergyUpdate;
    float elapsedSeconds = elapsedMillis / 1000.0f;
    float solarEnergyDelta_Wh = (solarPower_W * elapsedSeconds) / 3600.0f;

    static float solarEnergyAccumulator = 0.0f;
    static float solarEnergyAccumulator_AllTime = 0.0f;

    solarEnergyAccumulator += solarEnergyDelta_Wh;
    solarEnergyAccumulator_AllTime += solarEnergyDelta_Wh;

    if (solarEnergyAccumulator >= 1.0f) {
      SolarChargedEnergy += (int)solarEnergyAccumulator;
      solarEnergyAccumulator -= (int)solarEnergyAccumulator;
    }

    if (solarEnergyAccumulator_AllTime >= 1.0f) {
      SolarChargedEnergy_AllTime += (int)solarEnergyAccumulator_AllTime;
      solarEnergyAccumulator_AllTime -= (int)solarEnergyAccumulator_AllTime;
    }
  }

  lastSolarEnergyUpdate = currentTime;

  int end1 = micros();
  VeTime = end1 - start1;
  lastVEDataRead = currentTime;
}

// ── NMEA 0183 receive ────────────────────────────────────────────────────────
// Serial2 on GPIO6 (own opto channel, RJ3 p4), used by nothing else, so it runs at whatever baud/polarity
// the talker wants. RX only: no TX pin. Heading is a worked example, deliberately kept OUT of HeadingNMEA /
// IDX_HEADING_NMEA (the N2K receiver's); real use must be an explicit user-selected source, never a fallback.

// -1 = nothing decoded (as CSV4_n183Heading already ships), so a dead talker is not read as north.
void n183ClearHeading() {
  n183HeadingDeg = -1.0f;
  n183HdgRef = 0;
  dataTimestamps[IDX_N183_HDG] = 0;
}

void applyNMEA0183Serial() {
  n183ClearHeading();  // the port is about to change under it; a heading decoded at the old baud says nothing about the new one
  Serial2.end();
  Serial2.setRxBufferSize(2048);  // must precede begin(); 19200 fills the 256 B default in ~130 ms
  Serial2.begin(NMEA0183Baud, SERIAL_8N1, 6, -1, NMEA0183Invert == 1);
  while (Serial2.available()) Serial2.read();  // drop the partial line left by the old baud. flush() is TX-side only and Serial2 has no TX pin.
}

// One checksum-valid sentence, NUL-terminated, '$'/'!' and CRLF already stripped.
static void n183HandleSentence(char *s) {
  n183SentenceCount++;
  MARK_FRESH(IDX_N183);

  // Address is <talker><type> (e.g. "HCHDT"); the talker prefix varies by device, so match the type only.
  if (strlen(s) < 6 || s[5] != ',') return;
  const char *type = s + 2;
  uint8_t ref = 0;
  if (!strncmp(type, "HDT", 3) || !strncmp(type, "THS", 3)) ref = 2;       // true heading
  else if (!strncmp(type, "HDM", 3)) ref = 1;                              // magnetic heading
  else if (!strncmp(type, "HDG", 3)) ref = 1;                              // magnetic; deviation/variation fields ignored, so never call it true
  else return;

  char *deg = s + 6;
  char *end = strchr(deg, ',');
  if (end) *end = '\0';
  if (*deg == '\0') return;  // null field: talker is alive but has no fix/heading yet

  // THS field 2 is a mode indicator: only 'A' (autonomous) and 'D' (differential) are usable data.
  if (!strncmp(type, "THS", 3) && end) {
    char mode = end[1];
    if (mode != 'A' && mode != 'D') return;
  }

  float h = atof(deg);
  if (h < 0.0f || h > 360.0f) return;
  n183HeadingDeg = (h == 360.0f) ? 0.0f : h;
  n183HdgRef = ref;
  MARK_FRESH(IDX_N183_HDG);
}

// Pure RAM work, no UART access: the caller controls all driver-lock cost.
static char n183Line[96];   // longest standard sentence is 82 B; anything longer is noise
static uint8_t n183Len = 0;
static bool n183Overrun = false;

static void n183Feed(char c) {
  if (c == '$' || c == '!') {         // start of sentence: abandon whatever came before
    n183Len = 0;
    n183Overrun = false;
    return;
  }
  if (c != '\r' && c != '\n') {
    if (n183Len < sizeof(n183Line) - 1) n183Line[n183Len++] = c;
    else n183Overrun = true;
    return;
  }
  if (n183Len == 0) return;           // bare line ending, nothing buffered
  n183Line[n183Len] = '\0';
  uint8_t completed = n183Len;
  n183Len = 0;
  if (n183Overrun) { n183Overrun = false; n183ChecksumErrCount++; return; }

  // Sentences without "*HH" are unverifiable, so they count as errors rather than being trusted.
  char *star = strrchr(n183Line, '*');
  if (!star || star != n183Line + completed - 3) { n183ChecksumErrCount++; return; }
  *star = '\0';
  uint8_t sum = 0;
  for (char *p = n183Line; *p; p++) sum ^= (uint8_t)*p;
  if (sum != (uint8_t)strtol(star + 1, nullptr, 16)) { n183ChecksumErrCount++; return; }

  n183HandleSentence(n183Line);
}

// HARD REAL-TIME CONTRACT: never hold the control loop more than 500 us. Four independent limits:
// 1. per-tick byte cap; 2. micros() deadline after every 64 B chunk (unread bytes wait in the 2 KB ring);
// 3. block reads: read(buf, n) takes the UART lock once per chunk and never waits. Never byte-wise read()
//    (~2 us lock per byte) or readBytes() (blocks for getTimeout(), 1 s); 4. parsing runs on the RAM chunk.
// 512 B / 50 ms = 10 kB/s vs 3840 B/s at 38400 baud. Worst observed cost: ft_ReadNMEA0183.
#define N183_DEADLINE_US   250   // checked between chunks; leaves room for one more chunk under the 500 us budget
#define N183_TICK_MS       50
#define N183_MAX_PER_TICK  512
#define N183_BUDGET_US     500   // the promise being policed, not a control value

void ReadNMEA0183Data() {
  if (NMEA0183Data != 1) return;

  static unsigned long lastRead = 0;
  unsigned long nowMs = millis();
  if (nowMs - lastRead < N183_TICK_MS) return;
  lastRead = nowMs;

  const uint32_t t0 = micros();
  // Quiet talker ages out (10 s DATA_TIMEOUT, as N2K heading); not IDX_N183, which stays fresh on a
  // GPS-only talker. Inside the t0 window so the budget covers it.
  if (n183HdgRef != 0 && IS_STALE(IDX_N183_HDG)) n183ClearHeading();
  uint8_t buf[64];
  uint16_t total = 0;

  while (total < N183_MAX_PER_TICK) {
    size_t got = Serial2.read(buf, sizeof(buf));   // non-blocking: returns what is already buffered
    if (got == 0) break;
    total += got;
    for (size_t i = 0; i < got; i++) n183Feed((char)buf[i]);
    if ((uint32_t)(micros() - t0) >= N183_DEADLINE_US) break;
  }

  uint32_t spent = micros() - t0;
  if (spent > N183_BUDGET_US) {
    static unsigned long lastGripe = 0;
    if (nowMs - lastGripe > 60000UL) {
      lastGripe = nowMs;
      queueConsoleMessageF("WARNING: NMEA 0183 drain took %luus (budget %dus) - report this", (unsigned long)spent, N183_BUDGET_US);
    }
  }
}
// Maintenance reboot engine. Tier constants + full ladder description live with
// REBOOT_OPPORTUNISTIC_MS in Xregulator.ino. Runs every loop pass.
void checkAndRestart() {
  // Health requester: LargestInternalBlock (KB, cpuLoadTask's 20 s walk, field cut only) below the
  // TLS-death floor on every walk for 30 min. Brief HTTPS-handshake dips recover in seconds and
  // reset the timer, so this only latches when the heap is genuinely fragmented.
  // Each walk is judged once, by its own stamp: the value held through a charge is never a fresh sample,
  // and a charge between two low walks counts toward the 30 min.
  static uint32_t heapLowSince = 0;
  static bool heapLow = false;
  static uint32_t heapWalkSeen = 0;
  // A maintenance restart waits for demo exit: it would drop the unsaved real state the demo is holding aside. Demo's own RAM
  // use is not the unit's: walks taken in demo are never judged, and a low run starts again after the exit.
  if (demoSeal) { heapLow = false; heapWalkSeen = largestInternalAtMs; return; }
  unsigned long up = millis();  // device boots at millis()=0, so uptime IS millis(); the 72 h cap keeps us far from the 49.7-day wrap

  uint32_t walkAt = largestInternalAtMs;
  if (walkAt != heapWalkSeen) {
    heapWalkSeen = walkAt;
    __sync_synchronize();  // stamp before value, the reverse of walkInternalHeap()'s stores
    if (LargestInternalBlock > 0 && LargestInternalBlock < (size_t)REBOOT_HEAP_FLOOR_KB) {
      if (!heapLow) {
        heapLow = true;
        heapLowSince = walkAt;
      }
      if (!maintRebootHealthReq && walkAt - heapLowSince >= REBOOT_HEAP_LOW_HOLD_MS) {
        maintRebootHealthReq = true;
        queueConsoleMessage("Maintenance: contiguous RAM low for 30 min - reboot at next quiet window");
      }
    } else {
      heapLow = false;
    }
  }

  static unsigned long quietSince = 0;      // continuous-hold start of the current quiet window
  static unsigned long countdownStart = 0;  // 10-min warning start (relaxed/hard tiers only)
  static uint32_t fieldDownMs = 0;          // millis() | 1 once the restart's field-down began (0 = not begun)
  static int fieldDownOnOff = 0;            // OnOff then: a restart called off after the field-down puts it back (OnOff 0 is RAM only)
  auto fieldDownCallOff = []() { if (fieldDownMs) { fieldDownMs = 0; if (OnOff == 0) OnOff = fieldDownOnOff; } };

  bool wantReboot = maintRebootHealthReq || up >= REBOOT_OPPORTUNISTIC_MS;
  if (!wantReboot) {
    restartRemainingSec = 0;
    return;
  }

  // Absolute holds: no reboot through an OTA install or a guided test (g_autoTestActive covers them
  // all; each is bounded by its own timeout).
  if (otaInProgress || g_autoTestActive) {
    quietSince = 0;
    countdownStart = 0;
    fieldDownCallOff();
    restartRemainingSec = 0;
    return;
  }

  float vScale = SYSTEM_VOLTAGE_CLASS / 12.0f;
  // The alarms' voltage (fresh, not owner-ignored, none in Limp Home); a dead/absent INA228 reads ~0 V. Sensor-dead
  // must not block the ladder forever.
  float vBatt = 0.0f;
  bool vValid = alarmBatteryVoltage(vBatt) && vBatt > 5.0f;
  bool engineOff = !engineSpinning() && !g_engineSpinningNow;   // g_engineSpinningNow follows ignition when engine speed is ignored, where engineSpinning() is always false
  bool fieldOff = (fieldActiveStatus == 0);
  bool noClient = (events.count() == 0);
  // Unless the ring can drain (offline, WiFi with no internet, uploads off or blocked, every record waiting on a real
  // clock), there is nothing to wait for: the flush below dumps the un-uploaded ring to flash.
  bool cloudIdle = !core0Busy && (bufferedRecordCount == 0 || !sensorRingCanDrain());
  bool socOk = (!socInfoAvailable || !socShownOk() || socShownX100() >= REBOOT_SOC_FLOOR_X100);
  bool vQuietOk = (!vValid || vBatt >= REBOOT_VBAT_FLOOR_V * vScale);
  bool vBrownOk = (!vValid || vBatt >= REBOOT_VBAT_BROWNOUT_V * vScale);

  bool hardTier = (up >= REBOOT_HARD_MS);
  bool relaxedTier = (up >= REBOOT_RELAXED_MS);

  bool windowOk;
  if (hardTier) {
    windowOk = vBrownOk;  // engine/clients no longer defer; brown-out risk is the only battery hold
  } else if (relaxedTier) {
    windowOk = engineOff && fieldOff && cloudIdle && vQuietOk;
  } else {
    windowOk = engineOff && fieldOff && noClient && cloudIdle && socOk && vQuietOk;
  }

  if (!windowOk) {
    quietSince = 0;
    countdownStart = 0;
    fieldDownCallOff();
    restartRemainingSec = 0;
    return;
  }

  // Quiet/relaxed tiers: the window must hold 5 min continuously (lets the field-off upload
  // burst fire at 60-75 s and drain before we commit). Hard tier skips the hold — its 10-min
  // countdown is the notice period.
  if (!hardTier) {
    if (quietSince == 0) quietSince = up;
    if (up - quietSince < REBOOT_QUIET_HOLD_MS) {
      restartRemainingSec = 0;
      return;
    }
  }

  // Countdown only when someone could be watching (hard tier, or relaxed with a client). Window
  // conditions stay enforced, so an engine start or brown-out mid-countdown aborts it.
  if (hardTier || (relaxedTier && !noClient)) {
    if (countdownStart == 0) {
      countdownStart = up;
      queueConsoleMessage("Maintenance reboot in 10 minutes");
    }
    unsigned long cdElapsed = up - countdownStart;
    if (cdElapsed < RESTART_WARNING_WINDOW_MS) {
      uint32_t sec = (uint32_t)((RESTART_WARNING_WINDOW_MS - cdElapsed) / 1000UL);
      restartRemainingSec = (sec == 0) ? 1 : sec;
      return;
    }
  }

  // Field down first, the key-off way: OnOff 0 sends it through the normal shutdown ramp (runShutdownPath, every
  // protection live, the loop still running) to the GPIO4 cut. The park below waits until the cut has settled 32 s, so
  // the loop's own field-cut writers (field-off NVS and front saves, ledgers, logs, queued records) have run first.
  if (!fieldDownMs) {
    fieldDownMs = millis() | 1u;
    fieldDownOnOff = OnOff;
    queueConsoleMessage("Maintenance restart: field ramping down, then saving and restarting");
  }
  OnOff = 0;
  restartRemainingSec = 1;
  const bool fieldDownLate = (int32_t)(millis() - fieldDownMs) > (int32_t)REBOOT_FIELD_DOWN_WAIT_MS;
  if (!fieldCutSettled(12000) && !fieldDownLate) return;

  {
    restartRemainingSec = 1;  // keep banner visible through the shutdown sequence
    Serial.println("=== MAINTENANCE RESTART ===");

    // OnOff=0 is RAM-only: on reboot the device returns to the user's last OnOff state. The field is cut already unless
    // the ramp-down wait ran out; then it is cut here, as the restart itself would.
    if (!gpio4IsLow) Serial.println("Restart: field still up after the ramp-down wait - cutting it");
    Serial.println("Restart: hard-zero PWM and disable charging");
    apply_pwm_float(0.0f);
    dutyCycle = 0.0f;
    lastAppliedDuty = 0.0f;
    OnOff = 0;
    digitalWrite(4, LOW);
    gpio4IsLow = true;
    delay(500);            // brief settle so any in-flight tick sees OnOff=0
    esp_task_wdt_reset();

    // NVS drain: persist counters/extrema/lifetime values before reboot.
    Serial.println("Restart: flushing NVS");
    saveNVSDataFull();
    esp_task_wdt_reset();

    // Wait for any in-progress uploads (max 30 seconds)
    unsigned long shutdownStart = millis();
    int waitCycles = 0;

    while (core0Busy && (millis() - shutdownStart < 30000)) {
      esp_task_wdt_reset();
      delay(500);
      waitCycles++;

      if (waitCycles % 10 == 0) {
        Serial.printf("Waiting for upload to complete... %ds\n",
                      (waitCycles * 500) / 1000);
      }
    }

    if (core0Busy) {
      Serial.println("Upload still in progress after 30s, proceeding with restart");
      core0Busy = false;
    }

    // Wait for HTTP operations to fully complete
    delay(1000);
    esp_task_wdt_reset();

    // Final sensor window into the PSRAM ring, with its long-term plot record, as key-off Phase 2 does.
    uploadSensorHistory();

    // Un-uploaded telemetry (offline, AP, WiFi with no internet: cloudIdle waives the drain): dump the PSRAM ring to flash as
    // shutdown Phase 4 does; setup() restores it on next boot.
    if (!ringIsEmpty()) {
      Serial.printf("Maintenance restart: ring still has %u records - dumping to LittleFS\n",
                    (unsigned)sensorRingCount);
      dumpSensorRingToLittleFS();
    }

    // Key-off Phase 2's deferred saves: the loop ran them every pass until the park; this takes a button pressed since.
    if (pendingSaveCVTuningLog) {
      pendingSaveCVTuningLog = false;
      saveCVTuningLog();
    }
    if (pendingSaveTuningLog) {
      pendingSaveTuningLog = false;
      saveTuningLog();
    }
    if (pendingSaveSystemIDLog) {
      pendingSaveSystemIDLog = false;
      saveSystemIDLog();
    }
    if (pendingSaveSysidSweepLog) {
      pendingSaveSysidSweepLog = false;
      saveSysidSweepLog();
    }
    if (pendingSaveTuningSweepLog) {
      pendingSaveTuningSweepLog = false;
      saveTuningSweepLog();
    }
    if (pendingRpmAxisWipe) {  // before the flags it raises, so they drain here too
      pendingRpmAxisWipe = false;
      rpmAxisWipeExecute();
    }
    if (pendingImportBootAct) {
      uint16_t act = pendingImportBootAct;
      pendingImportBootAct = 0;
      importBootActRun(act);
    }
    if (pendingResetAlternatorHealth) {
      pendingResetAlternatorHealth = false;
      resetAlternatorHealth();
    }
    altHealthWindingCheck();
    if (pendingResetBoatPerformance) {
      pendingResetBoatPerformance = false;
      resetBoatPerformance();
    }
    if (pendingClearOverheatHistory) {
      pendingClearOverheatHistory = false;
      clearOverheatHistoryAction();
    }
    if (pendingSaveUserTableEdits) {
      pendingSaveUserTableEdits = false;
      saveUserTableEdits();
    }
    if (pendingSaveVesselInfo) {
      pendingSaveVesselInfo = false;
      saveVesselInfoToNvs();
    }
    esp_task_wdt_reset();

    // Writers the loop runs only with the field cut settled: their passes ran during the settle wait; this takes what
    // queued since, a wait that ran out, and the knee floors' 5-min throttle.
    ripTabSaveIfPending();
    faFlushDirtyNow();
    if (prev_zeroLogHead != zeroLogHead) dumpZeroLog();
    if (zeroFitHistCount > 0 && prev_zeroFitHistHead != zeroFitHistHead) dumpZeroFit();
    huntLedgerService();
    huntMapService();
    owRoleService();
    bhFlushCapNVS();
    overheatHistFlush();
    kneeLearnFlushNow();
    esp_task_wdt_reset();

    // Persist the long-term plot ring so the maintenance restart doesn't shed up to 15 min of
    // unflushed records (the periodic flush only fires every LONGTERM_DUMP_INTERVAL_MS).
    dumpLongTermRing();
    dumpUsageAccum();  // app-usage period counters span the restart via /usage.bin
    solarLedgerFlushNow();  // ledger + live day + learned ratio span the restart too
    // Best-ever fronts + their unsynced cloud-pending points (a quiet window can fall mid-sail). The field is cut here.
    altHealthSave();
    boatPerfSave();
    esp_task_wdt_reset();

    if (WiFi.getMode() != WIFI_OFF) {
      // "console" only: the client has no "status" listener
      events.send("Performing maintenance restart", "console");
      delay(500);             // Give events time to actually send
      events.close();         // Close all SSE connections
      gxEvents.close();
      delay(100);             // Let close complete
      WiFi.disconnect(true);
      delay(100);
    }

    Serial.println("=== RESTARTING NOW ===");
    Serial.flush();
    delay(100);
    writeFile(LittleFS, "/ScheduledRestart.flag", "1");
    esp_task_wdt_delete(NULL);
    delay(100);
    distHourCarryStash();   // RTC RAM, no flash: the Max 24-Hour Distance window continues after the restart
    ESP.restart();
  }
}
void captureResetReason() {
  String fileContent = settingRead(NK_LastResetReason);

  // Parse "last,ancient" format
  int commaPos = fileContent.indexOf(',');
  int previousLast = 0;
  int previousAncient = 0;

  if (commaPos > 0) {
    previousLast = fileContent.substring(0, commaPos).toInt();
    previousAncient = fileContent.substring(commaPos + 1).toInt();
  } else {
    previousLast = fileContent.toInt();  // Legacy: single value
    previousAncient = 0;
  }

  // Shift: previous last becomes new ancient
  ancientResetReason = previousLast;

  bool wasScheduled = false;
  if (fsExists("/ScheduledRestart.flag")) {
    String flagContent = readFile(LittleFS, "/ScheduledRestart.flag");
    if (flagContent == "1") {
      wasScheduled = true;
    }
    fsRemove("/ScheduledRestart.flag");
  }

  int rawReason = (int)esp_reset_reason();
  const uint32_t intent = g_rebootIntent;   // only the reboot path writes the tag; whatever else is there reads as none
  g_rebootIntent = 0;
  g_bootRebootWhy = ((intent & 0xFFFFFF00UL) == REBOOT_INTENT_TAG && (intent & 0xFFu) < REBOOT_WHY_COUNT)
                    ? (uint8_t)(intent & 0xFFu) : REBOOT_WHY_REMOTE;
  switch (rawReason) {
    case ESP_RST_POWERON: LastResetReason = 0; break;
    case ESP_RST_SW:
      if (wasScheduled) g_bootRebootWhy = REBOOT_WHY_REMOTE;
      LastResetReason = wasScheduled ? 11 : REBOOT_WHY_RESET[g_bootRebootWhy];  // 11=scheduled, 17-22=REBOOT_WHY_*, 1=unscheduled
      break;
    case ESP_RST_DEEPSLEEP: LastResetReason = 2; break;
    case ESP_RST_EXT: LastResetReason = 3; break;
    case ESP_RST_TASK_WDT: LastResetReason = 4; break;
    case ESP_RST_PANIC: LastResetReason = 5; break;
    case ESP_RST_BROWNOUT: LastResetReason = 6; break;
    case ESP_RST_INT_WDT: LastResetReason = 7; break;
    case ESP_RST_WDT: LastResetReason = 9; break;
    case ESP_RST_SDIO: LastResetReason = 10; break;
    case ESP_RST_PWR_GLITCH: LastResetReason = 12; break;
    case ESP_RST_CPU_LOCKUP: LastResetReason = 13; break;
    case ESP_RST_USB: LastResetReason = 14; break;
    case ESP_RST_JTAG: LastResetReason = 15; break;
    case ESP_RST_EFUSE: LastResetReason = 16; break;
    default: LastResetReason = 8; break;
  }

  // Raw codes for the BOOTED console line: the ROM per-CPU causes carry detail the esp-level
  // enum collapses (S3 ROM codes of interest: 15=RTCWDT_BROWN_OUT 18=SUPER_WDT 19=GLITCH_RTC
  // 23=POWER_GLITCH — full list in rom/rtc.h RESET_REASON).
  g_rawResetEsp = rawReason;
  g_rawResetRtc0 = (int)rtc_get_reset_reason(0);
  g_rawResetRtc1 = (int)rtc_get_reset_reason(1);

  // Power-on, brownout and glitch resets are power events even when RTC RAM survived; only these are firmware-caused.
  g_bootSoftReset = rawReason == ESP_RST_SW || rawReason == ESP_RST_PANIC || rawReason == ESP_RST_INT_WDT
                    || rawReason == ESP_RST_TASK_WDT || rawReason == ESP_RST_WDT || rawReason == ESP_RST_CPU_LOCKUP;
  if (!g_bootSoftReset) g_alarmLatchKeep = 0;   // a latched alarm survives only a firmware-caused reset: cycling the power clears it

  // Black box: capture last session's snapshot before loop() starts overwriting it, then
  // invalidate so a reset before the first loop pass can't replay this session's copy.
  memcpy(&g_blackBoxPrev, &g_blackBox, sizeof(g_blackBoxPrev));
  g_blackBoxPrevValid = (g_blackBoxPrev.magic == BLACKBOX_MAGIC);
  const bool bbWasDemo = (g_blackBoxPrev.magic == BLACKBOX_DEMO_MAGIC);   // reset during demo mode: simulated values, not a record
  g_blackBox.magic = 0;

  // Lifetime OV counters: bad magic = true power-down or a firmware layout change — start clean (no migration). Valid magic
  // carries them through.
  if (g_ovTel.magic != OVTEL_MAGIC) {
    memset(&g_ovTel, 0, sizeof(g_ovTel));
    g_ovTel.magic = OVTEL_MAGIC;
  }
  // Battery wear: a valid RTC copy is newer than the NVS one; otherwise loadNVSData() restores the NVS copy.
  g_batWearRtcValid = (g_batWear.magic == BW_MAGIC && g_batWear.headMagic == BW_MAGIC);
  if (!g_batWearRtcValid) batteryWearClear(g_batWear);

  Serial.printf("RESET: %s | esp=%d rtc0=%d rtc1=%d\n",
                resetReasonName(), g_rawResetEsp, g_rawResetRtc0, g_rawResetRtc1);
  if (g_blackBoxPrevValid) {
    char bbTemp[12];   // -999 is the store-side "no probe had read" marker (loop()); never print it raw
    if (g_blackBoxPrev.altTempF == -999) snprintf(bbTemp, sizeof(bbTemp), "n/a");
    else snprintf(bbTemp, sizeof(bbTemp), "%dF", (int)g_blackBoxPrev.altTempF);
    Serial.printf("BLACKBOX: up=%lus IBV=%.2fV duty=%.1f%% RPM=%d amps=%.1f altT=%s mode=%u stage=%u loop=%.1fms heap=%ldKB\n",
                  (unsigned long)(g_blackBoxPrev.upMillis / 1000UL), g_blackBoxPrev.ibv,
                  g_blackBoxPrev.duty, (int)g_blackBoxPrev.rpm, g_blackBoxPrev.measAmps,
                  bbTemp, g_blackBoxPrev.sysMode, g_blackBoxPrev.chargeStage,
                  g_blackBoxPrev.maxLoopUs / 1000.0f, (long)g_blackBoxPrev.minHeapKB);
  } else if (bbWasDemo) {
    Serial.println("BLACKBOX: the last session ended in demo mode (simulated readings) - not recorded");
  } else {
    Serial.println("BLACKBOX: RTC RAM lost - true power interruption preceded this boot");
  }

  // Save both values: "current,ancient"
  String saveStr = String(LastResetReason) + "," + String(ancientResetReason);
  settingWrite(NK_LastResetReason, saveStr.c_str());
}
void UpdateEngineFuel(unsigned long elapsedMillis) {
  // An ignored tach (or Limp Home) has no trustworthy RPM to look the flow up by (§4.8).
  if (RPM <= 0 || IgnoreRPM || LimpHome) {
    currentFuelGPH = 0.0f;  // engine off -> no live flow / economy
    currentNMPG = 0.0f;
    fcRun = false;          // break the steady-state run for the session fuel curve
    return;
  }

  float elapsedHours = elapsedMillis / 3600000.0f;

  // Find the number of valid entries (allow first entry to be zero for idle)
  int validEntries = 0;
  for (int i = 0; i < FUEL_TABLE_SIZE; i++) {
    if (fuelTableRPM[i] > 0 || i == 0) {  // Allow zero in first row
      validEntries = i + 1;
    } else {
      break;  // Stop at first zero (after row 0)
    }
  }

  if (validEntries == 0) {
    currentFuelGPH = 0.0f;  // no table configured -> no live flow / economy
    currentNMPG = 0.0f;
    fcRun = false;
    return;
  }

  // Top fuel-table breakpoint sets the curve's bin scale and a glitch ceiling that scales with the engine.
  float fuelTopRPM = fuelTableRPM[validEntries - 1];
  if (fuelTopRPM < 1.0f) fuelTopRPM = 4500.0f;  // guard a degenerate table
  currentFuelTopRPM = fuelTopRPM;               // published for the chart x-axis
  if (RPM >= fuelTopRPM * 1.5f) {               // 50% over redline -> treat as sensor glitch
    currentFuelGPH = 0.0f;
    currentNMPG = 0.0f;
    fcRun = false;
    return;
  }

  // Interpolate fuel consumption based on current RPM
  float fuelRate_GPH = 0.0f;

  if (RPM <= fuelTableRPM[0]) {
    fuelRate_GPH = fuelTableGPH[0];
  } else if (RPM >= fuelTableRPM[validEntries - 1]) {
    fuelRate_GPH = fuelTableGPH[validEntries - 1];
  } else {
    for (int i = 0; i < validEntries - 1; i++) {
      if (RPM >= fuelTableRPM[i] && RPM < fuelTableRPM[i + 1]) {
        float rpmRange = fuelTableRPM[i + 1] - fuelTableRPM[i];
        float fuelRange = fuelTableGPH[i + 1] - fuelTableGPH[i];
        float rpmOffset = RPM - fuelTableRPM[i];
        fuelRate_GPH = fuelTableGPH[i] + (rpmOffset / rpmRange) * fuelRange;
        break;
      }
    }
  }

  // Publish live fuel flow + economy for the dashboard (gal/hr, naut mi/gal).
  // Economy = SOG (knots = naut mi/hr) / flow (gal/hr); 0 when not moving or no GPS speed.
  currentFuelGPH = fuelRate_GPH;
  // Stale gate matches the trip logic: SOGNMEA is never zeroed on GPS loss, so without
  // IS_STALE a frozen speed keeps NMPG live-looking and freezes fuel-curve bins with it.
  currentNMPG = (fuelRate_GPH > 0.0f && SOGNMEA > 0.0f && !IS_STALE(IDX_SOG_NMEA)) ? (SOGNMEA / fuelRate_GPH) : 0.0f;

  // Session fuel-economy curve, settle-then-measure: RPM and SOG must stay in band (max-min <= tol) for
  // fuelCurveSettleSec, then the mpg mean over fuelCurveSampleSec overwrites the bin and the cycle restarts
  // while still steady. Any band break / stop / no-GPS reseeds.
  if (!IgnoreRPM && currentNMPG > 0.0f && SOGNMEA > 0.0f && !IS_STALE(IDX_SOG_NMEA)) {   // ignored tach: no RPM-indexed bins (§4.8)
    uint32_t nowMs = millis();
    float r = RPM, s = SOGNMEA;
    bool inBand = false;
    if (fcRun) {
      float rMin = min(fcRpmMin, r), rMax = max(fcRpmMax, r);
      float sMin = min(fcSpdMin, s), sMax = max(fcSpdMax, s);
      if ((rMax - rMin) <= fuelCurveRpmTol && (sMax - sMin) <= fuelCurveSpdTol) {
        inBand = true;
        fcRpmMin = rMin; fcRpmMax = rMax; fcSpdMin = sMin; fcSpdMax = sMax;  // extend the run
        uint32_t elapsed = nowMs - fcRunStartMs;
        uint32_t settleMs = (uint32_t)(fuelCurveSettleSec * 1000.0f);
        uint32_t sampleMs = (uint32_t)(fuelCurveSampleSec * 1000.0f);
        if (elapsed >= settleMs) {                  // settled -> accumulate the sample window
          fcSampleMpgSum += currentNMPG;
          fcSampleRpmSum += r;
          fcSampleCount++;
        }
        if (elapsed >= settleMs + sampleMs) {       // sample window complete -> freeze the bin
          if (fcSampleCount > 0) {
            float avgMpg = (float)(fcSampleMpgSum / (double)fcSampleCount);
            float avgRpm = (float)(fcSampleRpmSum / (double)fcSampleCount);  // band centroid picks the bin
            float binW = fuelTopRPM / (float)FUELCURVE_BINS;                 // universal: width scales with engine
            int bin = (binW > 0.0f) ? (int)(avgRpm / binW) : -1;
            if (bin >= FUELCURVE_BINS) bin = FUELCURVE_BINS - 1;             // clamp top bin (RPM at/above redline)
            if (bin >= 0 && bin < FUELCURVE_BINS) fuelCurveNMPG[bin] = avgMpg;  // overwrite bin
          }
          // restart the settle->sample cycle, still steady (reseed band + accumulators at this sample)
          fcRunStartMs = nowMs;
          fcRpmMin = fcRpmMax = r; fcSpdMin = fcSpdMax = s;
          fcSampleMpgSum = 0; fcSampleRpmSum = 0; fcSampleCount = 0;
        }
      }
    }
    if (!inBand) {   // first entry, or band broke -> start a fresh settle, reseeded at this sample
      fcRun = true;
      fcRpmMin = fcRpmMax = r; fcSpdMin = fcSpdMax = s; fcRunStartMs = nowMs;
      fcSampleMpgSum = 0; fcSampleRpmSum = 0; fcSampleCount = 0;
    }
  } else {
    fcRun = false;  // stopped or no GPS speed -> break the run
  }

  float fuelConsumed_Gallons = fuelRate_GPH * elapsedHours;
  float fuelConsumed_Liters = fuelConsumed_Gallons * 3.78541;

  static float engineFuelAccumulator = 0.0f;
  static float engineFuelAccumulator_AllTime = 0.0f;

  engineFuelAccumulator += fuelConsumed_Liters;
  engineFuelAccumulator_AllTime += fuelConsumed_Liters;

  if (engineFuelAccumulator >= 0.01f) {
    float toAdd = floor(engineFuelAccumulator * 100.0f) / 100.0f;  // Round down to nearest 0.01 L
    EngineFuelUsed += toAdd;
    engineFuelAccumulator -= toAdd;  // Keep the fractional remainder
  }

  if (engineFuelAccumulator_AllTime >= 0.01f) {
    float toAdd = floor(engineFuelAccumulator_AllTime * 100.0f) / 100.0f;
    EngineFuelUsed_AllTime += toAdd;
    engineFuelAccumulator_AllTime -= toAdd;  // Keep the fractional remainder
  }
}
// Session time-weighted averages (AvgSOC, AvgSpeed): globals, not function statics, so demo mode can put them back at
// exit (DEMO_LIFETIME_LIST); a static here kept the simulated boat's SoC and speed in the real session average
double socAccumulator = 0.0;  // %·s (session)
double totalSocSampleTime = 0.0;  // Session seconds tracked — double so it carries the same fractional seconds as the numerator
double speedAccumulator = 0.0;  // kt·s (session)
double totalSpeedSampleTime = 0.0;  // Session seconds — double so it carries the same fractional seconds as the numerator
void UpdateBatterySOC(unsigned long elapsedMillis) {
  float elapsedSeconds = elapsedMillis / 1000.0f;
  // ===== Battery state monitoring =====
  float currentBatteryVoltage = getBatteryVoltage();
  Voltage_scaled = currentBatteryVoltage * 100;  // V × 100 for precision
  float batteryCurrentForSoC = getBatteryCurrent();  // dedicated battery source, not alternator
  BatteryCurrent_scaled = batteryCurrentForSoC * 100;  // A × 100 for precision
  // positive = charging, negative = discharging
  BatteryPower_scaled = (Voltage_scaled * BatteryCurrent_scaled) / 100;  // W × 100
  float batteryPower_W = BatteryPower_scaled / 100.0f;
  float energyDelta_Wh = (batteryPower_W * elapsedSeconds) / 3600.0f;
  // Battery-side tracking needs a real, fresh Bcur (§10.6: a dead INA228 must not integrate its last value
  // forever). A stale interval is dropped, not back-filled; the 2.5 s window (2x slow-mode read) means only
  // a real gap lands here.
  if (HAS_BATT_SHUNT && bcurFresh()) {
    static float chargedEnergyAccumulator = 0.0f;
    static float dischargedEnergyAccumulator = 0.0f;
    static float chargedEnergyAccumulator_AllTime = 0.0f;
    static float dischargedEnergyAccumulator_AllTime = 0.0f;
    const bool battEnergyOk = ibvFresh() && !IgnoreBattVMain;   // energy also needs a live, trusted bus voltage (as altEnergyOk below); coulomb counting does not
    if (battEnergyOk && BatteryCurrent_scaled > 0) {
      chargedEnergyAccumulator += energyDelta_Wh;
      chargedEnergyAccumulator_AllTime += energyDelta_Wh;
      if (chargedEnergyAccumulator >= 1.0f) {
        ChargedEnergy += (int)chargedEnergyAccumulator;
        ChargeCycleEnergy += (int)chargedEnergyAccumulator;
        chargedEnergyAccumulator -= (int)chargedEnergyAccumulator;
      }
      if (chargedEnergyAccumulator_AllTime >= 1.0f) {
        ChargedEnergy_AllTime += (int)chargedEnergyAccumulator_AllTime;
        chargedEnergyAccumulator_AllTime -= (int)chargedEnergyAccumulator_AllTime;
      }
    } else if (battEnergyOk && BatteryCurrent_scaled < 0) {
      dischargedEnergyAccumulator += abs(energyDelta_Wh);
      dischargedEnergyAccumulator_AllTime += abs(energyDelta_Wh);
      if (dischargedEnergyAccumulator >= 1.0f) {
        DischargedEnergy += (int)dischargedEnergyAccumulator;
        dischargedEnergyAccumulator -= (int)dischargedEnergyAccumulator;
      }
      if (dischargedEnergyAccumulator_AllTime >= 1.0f) {
        DischargedEnergy_AllTime += (int)dischargedEnergyAccumulator_AllTime;
        dischargedEnergyAccumulator_AllTime -= (int)dischargedEnergyAccumulator_AllTime;
      }
    }

    // ===== Coulomb counting (SoC) =====

    static float coulombAccumulator_Ah = 0.0f;
    float batteryCurrent_A = BatteryCurrent_scaled / 100.0f;
    float deltaAh = (batteryCurrent_A * elapsedSeconds) / 3600.0f;
    if (BatteryCurrent_scaled >= 0) {
      // Charging - apply charge efficiency (not all energy makes it in)
      // ChargeEfficiency_scaled is % x 10 (990 = 99.0 %)
      float batteryDeltaAh = deltaAh * (ChargeEfficiency_scaled / 1000.0f);
      coulombAccumulator_Ah += batteryDeltaAh;
    } else {
      // Discharging - apply Peukert compensation for high discharge rates
      float dischargeCurrent_A = abs(batteryCurrent_A);
      float peukertThreshold = BatteryCapacity_Ah / 100.0f;  // C/100 threshold

      if (dischargeCurrent_A > peukertThreshold) {
        float peukertExponent = PeukertExponent_scaled / 100.0f;
        dischargeCurrent_A = constrain(dischargeCurrent_A, 0, BatteryCapacity_Ah);  // Max 1C
        // Peukert: effective drain = I*(I/I_rated)^(k-1); above-rated discharge counts FASTER (factor > 1).
        float currentRatio = dischargeCurrent_A / PeukertRatedCurrent_A;
        float peukertFactor = pow(currentRatio, peukertExponent - 1.0f);
        peukertFactor = constrain(peukertFactor, 0.5f, 2.0f);  // Sanity limits
        float batteryDeltaAh = deltaAh * peukertFactor;
        coulombAccumulator_Ah += batteryDeltaAh;
      } else {
        coulombAccumulator_Ah += deltaAh;
      }
    }

    if (abs(coulombAccumulator_Ah) >= 0.01f) {
      int deltaAh_scaled = (int)(coulombAccumulator_Ah * 100.0f);
      CoulombCount_Ah_scaled += deltaAh_scaled;
      coulombAccumulator_Ah -= (deltaAh_scaled / 100.0f);  // Keep remainder
    }

    int capAhX100 = BatteryCapacity_Ah * 100;
    if (capAhX100 < 1) capAhX100 = 1;  // guard: 0 Ah capacity (bad import / unset NVS) must not divide-by-zero into SOC
    CoulombCount_Ah_scaled = constrain(CoulombCount_Ah_scaled, 0, capAhX100);
    float SoC_float = (float)CoulombCount_Ah_scaled / (float)capAhX100 * 100.0f;
    SOC_percent = (int)(SoC_float * 100);  // Store as percentage × 100 for 2 decimals

    // Capacity tracker (OCV-anchored) on FILTERED voltage (getFiltV): rest/OCV is a slow read, not a safety path.
    // Temp coefficient belongs to the bank: measured battery temp in °C, or NAN (normalization then switches off).
    // An owner-ignored main reading must not set the rest anchor: external decision voltage, else NAN (Ah bridge only).
    float capV = getFiltV();
    if (IgnoreBattVMain) { float extCapV; capV = chargeDecisionExternalV(extCapV) ? extCapV : NAN; }
    capTrackTick(BatteryCurrent_scaled / 100.0f, capV,
                 isfinite(battTempActiveF) ? (battTempActiveF - 32.0f) / 1.8f : NAN, elapsedSeconds);

    // ===== Full charge detection (any charging source) =====
    // BatteryCurrent_scaled is A x 100 and TailCurrent % of capacity, so the threshold is TailCurrent x Capacity.
    // Decision voltage follows BatteryVoltageSource; Voltage_scaled stays the INA228 value the energy figures use.
    // An owner-ignored main reading decides nothing unless a usable external source exists.
    float extV;
    const bool decisionVTrusted = !IgnoreBattVMain || chargeDecisionExternalV(extV);
    const int ChargeDecisionV_scaled = (int)(getChargeDecisionVoltage() * 100.0f);
    if (decisionVTrusted && (abs(BatteryCurrent_scaled) <= (TailCurrent * BatteryCapacity_Ah)) && (ChargeDecisionV_scaled >= ChargedVoltage_Scaled)) {
      FullChargeTimer += elapsedSeconds;

      if (FullChargeTimer >= ChargedDetectionTime) {
        SOC_percent = 10000;  // 100.00%
        CoulombCount_Ah_scaled = BatteryCapacity_Ah * 100;

        static unsigned long lastFullChargeMessage = 0;
        if (!FullChargeDetected || millis() - lastFullChargeMessage > 60000) {
          char msg[128];
          queueConsoleMessageF("BATTERY: Full charge detected - SoC reset to 100%% (V=%.2fV >= %.2fV src=%s, I=%.2fA, Timer=%lus)",
                               ChargeDecisionV_scaled / 100.0, ChargedVoltage_Scaled / 100.0,
                               chargeDecisionVoltageSourceName(),
                               BatteryCurrent_scaled / 100.0, (unsigned long)FullChargeTimer);
          lastFullChargeMessage = millis();
        }

        // Once per event: capTrackOnFull validates the low anchor + span and emits a dated point.
        if (!FullChargeDetected) {
          uint32_t nowEpoch = clockIsReal() ? (timeBase + (millis() - timeBaseMillis) / 1000) : 0;
          capTrackOnFull(nowEpoch, isfinite(battTempActiveF) ? (battTempActiveF - 32.0f) / 1.8f : NAN);
        }

        FullChargeDetected = true;
        coulombAccumulator_Ah = 0.0f;
      }
    } else {
      FullChargeTimer = 0;
      FullChargeDetected = false;
    }
  }
  if (socShownOk()) wmIgnUpdate(wmIgn_SOC, socShownX100() / 100.0f);   // ignition-cycle watermark of the SoC shown (float percent, 0..100)

  // ===== Alternator-specific tracking =====

  // A held (stale) or owner-ignored reading earns no on-time, energy or fuel (§10.5); the energy terms
  // also need a live, trusted bus voltage (tiers 3/4 hold IBV). LimpHome ignores every sensor.
  // Field enable must be up: with it cut, a reading above CurrentThreshold (default below one ADC count) is Hall noise.
  alternatorIsOn = altAmpsFresh() && !IgnoreAltCurrent && !LimpHome && !gpio4IsLow && (MeasuredAmps > CurrentThreshold);
  const bool altEnergyOk = alternatorIsOn && ibvFresh() && !IgnoreBattVMain;

  if (alternatorIsOn) {
    alternatorOnAccumulator += elapsedMillis;
    if (alternatorOnAccumulator >= 1000) {
      int secondsRun = alternatorOnAccumulator / 1000;
      AlternatorOnTime += secondsRun;
      AlternatorOnTime_AllTime += secondsRun;
      alternatorOnAccumulator %= 1000;  // Keep remainder milliseconds
    }

    static float alternatorEnergyAccumulator = 0.0f;
    static float alternatorEnergyAccumulator_AllTime = 0.0f;
    float alternatorPower_W = altEnergyOk ? (currentBatteryVoltage * MeasuredAmps) : 0.0f;
    if (alternatorPower_W > alt_power_max_alltime_w) alt_power_max_alltime_w = alternatorPower_W;  // leaderboard: peak alt power
    float altEnergyDelta_Wh = (alternatorPower_W * elapsedSeconds) / 3600.0f;

    if (altEnergyDelta_Wh > 0) {
      alternatorEnergyAccumulator += altEnergyDelta_Wh;
      alternatorEnergyAccumulator_AllTime += altEnergyDelta_Wh;
      if (alternatorEnergyAccumulator >= 1.0f) {
        AlternatorChargedEnergy += (int)alternatorEnergyAccumulator;
        alternatorEnergyAccumulator -= (int)alternatorEnergyAccumulator;
      }
      if (alternatorEnergyAccumulator_AllTime >= 1.0f) {
        AlternatorChargedEnergy_AllTime += (int)alternatorEnergyAccumulator_AllTime;
        alternatorEnergyAccumulator_AllTime -= (int)alternatorEnergyAccumulator_AllTime;
      }
      // ===== Alternator fuel attribution =====

      float energyJoules = altEnergyDelta_Wh * 3600.0f;
      const float engineEfficiency = 0.30f;              // Engine: fuel → mechanical (30%)
      const float alternatorEfficiency = 0.50f;          // Alt: mechanical → electrical (50%)

      float fuelEnergyUsed_J = energyJoules / (engineEfficiency * alternatorEfficiency);
      const float dieselEnergy_J_per_mL = 36000.0f;  // Energy content of diesel

      float fuelUsed_mL = fuelEnergyUsed_J / dieselEnergy_J_per_mL;
      float fuelUsed_L = fuelUsed_mL / 1000.0f;

      static float fuelAccumulator = 0.0f;
      static float fuelAccumulator_AllTime = 0.0f;
      fuelAccumulator += fuelUsed_L;
      fuelAccumulator_AllTime += fuelUsed_L;

      if (fuelAccumulator >= 0.01f) {
        float toAdd = floor(fuelAccumulator * 100.0f) / 100.0f;  // Round down to nearest 0.01 L
        AlternatorFuelUsed += toAdd;
        fuelAccumulator -= toAdd;  // Keep the fractional remainder
      }
      if (fuelAccumulator_AllTime >= 0.01f) {
        float toAdd = floor(fuelAccumulator_AllTime * 100.0f) / 100.0f;
        AlternatorFuelUsed_AllTime += toAdd;
        fuelAccumulator_AllTime -= toAdd;  // Keep the fractional remainder
      }
    }
  }

  // ===== Charge cycles: one cycle = one battery capacity of energy charged =====
  // Nominal V is the user-entered class, never measured (a deeply discharged 24 V bank below 16 V would bucket as 12 V).
  float nominalVoltage = (float)SYSTEM_VOLTAGE_CLASS;

  float batteryCapacity_Wh = BatteryCapacity_Ah * nominalVoltage;

  if (batteryCapacity_Wh > 0) {
    ChargeCycles = (ChargeCycleEnergy / batteryCapacity_Wh);  //Units: Wh
    ChargeCycles_AllTime = (ChargedEnergy_AllTime) / batteryCapacity_Wh;
  }

  // Average SoC of the SoC shown (the owner's selected network monitor, else the shunt count); none without either.
  if (socShownOk()) {
    // ===== AVERAGE SOC TRACKING (TIME-WEIGHTED) =====
    // socAccumulator_AllTime and totalSocSampleTime_AllTime are globals, not statics here

    float currentSOC = socShownX100() / 100.0f;  // Convert to actual percentage

    socAccumulator += currentSOC * elapsedSeconds;
    socAccumulator_AllTime += (double)currentSOC * elapsedSeconds;
    totalSocSampleTime += elapsedSeconds;  // no integer cast: the denominator must carry the same fractional seconds as the numerator
    totalSocSampleTime_AllTime += elapsedSeconds;

    if (totalSocSampleTime > 0) {
      AvgSOC = socAccumulator / totalSocSampleTime;
    }
    if (totalSocSampleTime_AllTime > 0) {
      AvgSOC_AllTime = socAccumulator_AllTime / totalSocSampleTime_AllTime;
    }
  }


  totalPoweredTime_AllTime += elapsedSeconds;

  // A held (dead INA), never-read (0 V) or owner-ignored reading would enter the persisted lifetime average at full weight.
  if (ibvFresh() && !IgnoreBattVMain && !LimpHome) {
    totalVoltageSampleTime_AllTime += elapsedSeconds;

    // voltageAccumulator_AllTime = 0.0f; don't do this shit anymore
    float currentVoltage = getBatteryVoltage();
    voltageAccumulator_AllTime += currentVoltage * elapsedSeconds;
  }

  if (totalVoltageSampleTime_AllTime > 0) {
    AvgVoltage_AllTime = voltageAccumulator_AllTime / totalVoltageSampleTime_AllTime;
  }
}
// Ignition forced on: Ignition Override (no ignition wire), or demo mode, whose simulated boat has the key on throughout
// (RAM only; the owner's Ignition Override setting is untouched).
bool ignitionForcedOn() { return IgnitionOverride == 1 || demoSeal; }
// The key is on, for the at-rest alarm gates. A forced-on ignition is no key at all, so the
// engine alone says whether the boat is in use and a switch left on at anchor stays silent.
bool keyOnForAlarms() { return Ignition == 1 && !ignitionForcedOn(); }
// Engine stopped, for sailing stats. With a forced-on ignition engine speed decides alone;
// with engine speed also ignored nothing can tell motoring from sailing, so none is counted.
bool sailingEngineOff() {
  const bool rpmIgnored = IgnoreRPM || LimpHome;
  if (ignitionForcedOn()) return !rpmIgnored && RPM < 50;
  return (rpmIgnored || RPM < 50) && Ignition == 0;
}
static bool odoBaselineReset = true;
// Demo exit: the baseline is the simulated boat's last position, so the next real fix starts a new one
void odometerRebaseline() { odoBaselineReset = true; }
void UpdateTravelStatistics(unsigned long elapsedMillis) {
  // ===== DISTANCE CALCULATION - Using GPS position (Haversine) =====

  // gpsValid is shared with trip-tracking below — not stale, not NaN, not (0,0);
  // the (0,0) check rejects the "boot before first fix" sentinel.
  bool gpsValid = !IS_STALE(IDX_LATITUDE_NMEA) && !IS_STALE(IDX_LONGITUDE_NMEA)
                  && !isnan(LatitudeNMEA) && !isnan(LongitudeNMEA)
                  && !(LatitudeNMEA == 0.0 && LongitudeNMEA == 0.0);
  float tripDistanceDelta_nm = 0.0f;  // jump-filtered delta for the trip accumulator

  if (gpsValid) {
    static double lastLat = 0;
    static double lastLon = 0;
    static uint32_t lastFixMs = 0;

    if (odoBaselineReset) {
      lastLat = LatitudeNMEA;
      lastLon = LongitudeNMEA;
      lastFixMs = millis();
      odoBaselineReset = false;
    } else {
      double distanceDelta_nm = calculateHaversineDistance(lastLat, lastLon, LatitudeNMEA, LongitudeNMEA);

      // Jitter gate: the baseline moves only once the fix is 10 m away, and SOG < 0.5 kn rebaselines without
      // counting; otherwise position noise adds miles a day at anchor.
      const double ODO_DEADBAND_NM = 10.0 / 1852.0;
      if (distanceDelta_nm >= ODO_DEADBAND_NM) {
        uint32_t nowMs = millis();
        uint32_t dtMs = nowMs - lastFixMs;
        float impliedKn = (dtMs > 0) ? (float)(distanceDelta_nm / (dtMs / 3600000.0)) : 9999.0f;
        bool sogStopped = !IS_STALE(IDX_SOG_NMEA) && SOGNMEA < 0.5f;

        // Implied-speed gate: a <= 5 min gap at < 150 kt is real motion (fast powerboats; GPS teleports imply
        // hundreds of kt); anything else rebaselines.
        if (!sogStopped && dtMs <= 300000UL && impliedKn < 150.0f) {
          static float distanceAccumulator = 0.0f;
          static float distanceAccumulator_AllTime = 0.0f;
          static float sailingDistAccumulator_AllTime = 0.0f;  // engine-off miles (leaderboard)

          distanceAccumulator += (float)distanceDelta_nm;
          distanceAccumulator_AllTime += (float)distanceDelta_nm;
          if (boatIsSail() && sailingEngineOff()) sailingDistAccumulator_AllTime += (float)distanceDelta_nm;  // under sail = sailboat + engine off (matches sailing_days gate)

          if (distanceAccumulator >= 0.01f) {
            TotalDistance += distanceAccumulator;
            distanceAccumulator = 0.0f;
          }
          if (distanceAccumulator_AllTime >= 0.01f) {
            TotalDistance_AllTime += distanceAccumulator_AllTime;
            distanceAccumulator_AllTime = 0.0f;
          }
          if (sailingDistAccumulator_AllTime >= 0.01f) {
            sailing_dist_alltime += sailingDistAccumulator_AllTime;
            sailingDistAccumulator_AllTime = 0.0f;
          }

          tripDistanceDelta_nm = (float)distanceDelta_nm;  // reuse validated delta for trip
        }

        lastLat = LatitudeNMEA;
        lastLon = LongitudeNMEA;
        lastFixMs = nowMs;
      }
    }
  }

  // Longest single trip: ends after 60 min of invalid GPS or SOG < 1.5 kn. A trip restored from NVS waits for
  // time sync, then resumes (< 1 h old) or finalizes; no sync within 10 min of boot finalizes it.
  {
    if (tripPendingRecovery) {
      // A cold boot's NVS estimate leaves out the time off, so every saved trip would look fresh: wait for a real clock.
      if (timeIsSynced && timeBase > 0 && (!softClockColdSeeded || clockIsReal())) {
        uint32_t nowEpoch = timeBase + (millis() - timeBaseMillis) / 1000;
        bool fresh = (currentTripLastUpdateEpoch > 0)
                  && (nowEpoch >= currentTripLastUpdateEpoch)
                  && ((nowEpoch - currentTripLastUpdateEpoch) < 3600UL);
        if (fresh) {
          tripActive = true;
        } else {
          if (currentTripDistanceNm > LongestSingleTrip_Nm_AllTime) LongestSingleTrip_Nm_AllTime = currentTripDistanceNm;
          tripActive = false;
          currentTripDistanceNm = 0.0f;
          currentTripLastUpdateEpoch = 0;
        }
        tripPendingRecovery = false;
      } else if (millis() > 600000UL) {
        // 10 min since boot without a time sync — finalize conservatively so the saved trip isn't held in limbo forever.
        if (currentTripDistanceNm > LongestSingleTrip_Nm_AllTime) LongestSingleTrip_Nm_AllTime = currentTripDistanceNm;
        tripActive = false;
        currentTripDistanceNm = 0.0f;
        currentTripLastUpdateEpoch = 0;
        tripPendingRecovery = false;
      }
    }

    if (!tripPendingRecovery) {
      bool sogValid = !IS_STALE(IDX_SOG_NMEA) && SOGNMEA >= 0;
      float sog_kn = sogValid ? SOGNMEA : 0.0f;  // stale SOG counts as no motion

      if (gpsValid && sog_kn >= 1.5f) {
        timeSinceLastMotion = 0;
        timeSinceLastValidGps = 0;
        if (!tripActive) {
          tripActive = true;
          currentTripDistanceNm = 0.0f;
        }
        currentTripDistanceNm += tripDistanceDelta_nm;
        // timeBase epoch (GPS/phone time never sets the system clock); left 0 unsynced so boot recovery finalizes.
        if (timeIsSynced) currentTripLastUpdateEpoch = timeBase + (millis() - timeBaseMillis) / 1000;
      } else {
        if (!gpsValid)     timeSinceLastValidGps += elapsedMillis;
        else               timeSinceLastValidGps = 0;
        if (sog_kn < 1.5f) timeSinceLastMotion   += elapsedMillis;
        else               timeSinceLastMotion   = 0;

        if (tripActive && (timeSinceLastMotion >= 3600000UL || timeSinceLastValidGps >= 3600000UL)) {
          if (currentTripDistanceNm > LongestSingleTrip_Nm_AllTime) {
            LongestSingleTrip_Nm_AllTime = currentTripDistanceNm;
          }
          tripActive = false;
          currentTripDistanceNm = 0.0f;
        }
      }
    }
  }

  // Rolling 24 h max distance (lb-max-24hr): 24 hourly buckets, bucket[head] in progress (~1 h leading-edge undercount).
  {
    uint32_t now = millis();
    if (distHourStartMs == 0) distHourStartMs = now;  // first-tick init
    while ((uint32_t)(now - distHourStartMs) >= 3600000UL) {
      distHourHead = (distHourHead + 1) % 24;
      distHourBuckets[distHourHead] = 0.0f;
      distHourStartMs += 3600000UL;
    }
    distHourBuckets[distHourHead] += tripDistanceDelta_nm;
    float rollingSum = 0.0f;
    for (uint8_t i = 0; i < 24; i++) rollingSum += distHourBuckets[i];
    if (rollingSum > Max24hrDistance_AllTime) Max24hrDistance_AllTime = rollingSum;
  }

  UpdateAnchorageDetection(gpsValid);

  // ===== Speed: SOGNMEA time-weighted average =====

  // IS_SEEN too: with no GPS, IS_STALE reads an unstamped 0 as fresh for the first DATA_TIMEOUT of every
  // boot, adding 0 kt at full weight to the persisted lifetime average.
  if (!IS_SEEN(IDX_SOG_NMEA) || IS_STALE(IDX_SOG_NMEA) || SOGNMEA < 0) {
    return;
  }

  if (avgSpeedResetRequested) {   // zeroing AvgSpeed alone came straight back from these on the next sample
    avgSpeedResetRequested = false;
    speedAccumulator = 0.0;
    totalSpeedSampleTime = 0.0;
  }

  float elapsedSeconds = elapsedMillis / 1000.0f;

  speedAccumulator += (double)SOGNMEA * (double)elapsedSeconds;  // both accumulators are double; a float product would round the increment away
  speedAccumulator_AllTime += (double)SOGNMEA * (double)elapsedSeconds;
  totalSpeedSampleTime += elapsedSeconds;  // no integer cast: the denominator must carry the same fractional seconds as the numerator
  totalSpeedSampleTime_AllTime += elapsedSeconds;

  if (totalSpeedSampleTime > 0) {
    AvgSpeed = speedAccumulator / totalSpeedSampleTime;
  }
  if (totalSpeedSampleTime_AllTime > 0) {
    AvgSpeed_AllTime = speedAccumulator_AllTime / totalSpeedSampleTime_AllTime;
  }
}

void distHourCarryStash() {
  memcpy(g_distCarry.buckets, distHourBuckets, sizeof(g_distCarry.buckets));
  g_distCarry.head = distHourHead;
  g_distCarry.elapsedMs = millis() - distHourStartMs;
  g_distCarry.magic = DIST_CARRY_MAGIC;
}
void distHourCarryAdopt() {
  if (g_bootSoftReset && g_distCarry.magic == DIST_CARRY_MAGIC && g_distCarry.head < 24) {
    memcpy(distHourBuckets, g_distCarry.buckets, sizeof(g_distCarry.buckets));
    distHourHead = (uint8_t)g_distCarry.head;
    distHourStartMs = millis() - g_distCarry.elapsedMs;   // wraps below 0 on purpose: the loop's unsigned (now - start) stays exact
  }
  g_distCarry.magic = 0;
}

// One sample/min into the PSRAM ring while GPS + depth are valid. A contiguous 5 h span (no gap > 10 min),
// swing < 100 yd and depth range 2-100 ft updates DeepestAnchorage_Ft_AllTime with its mean depth.
void UpdateAnchorageDetection(bool gpsValid) {
  if (!anchorageRing) return;
  const uint32_t SAMPLE_INTERVAL_MS  = 60000UL;            // 1-minute sample cadence
  const uint32_t WINDOW_SPAN_MS      = 5UL * 3600UL * 1000UL; // 5 hours
  const uint32_t GAP_TOLERANCE_MS    = 10UL * 60UL * 1000UL;  // 10 min reboot/dropout tolerance
  const double   MAX_SWING_NM        = 0.0494;             // ~100 yards
  const float    MIN_DEPTH_CHANGE_FT = 2.0f;
  const float    MAX_DEPTH_CHANGE_FT = 100.0f;
  uint32_t now = millis();
  if ((uint32_t)(now - lastAnchorageSampleMs) < SAMPLE_INTERVAL_MS) return;
  // Only sample when we have BOTH valid GPS AND fresh depth — otherwise the window can't qualify.
  if (!gpsValid || IS_STALE(IDX_WATER_DEPTH)) {
    lastAnchorageSampleMs = now;  // throttle gate; skip this sample (gap will be detected on resume)
    return;
  }
  anchorageRing[anchorageRingHead].sampleMs = now;
  anchorageRing[anchorageRingHead].lat = LatitudeNMEA;
  anchorageRing[anchorageRingHead].lon = LongitudeNMEA;
  anchorageRing[anchorageRingHead].depth_ft = WaterDepth_m * 3.28084f;
  anchorageRingHead = (anchorageRingHead + 1) % ANCHORAGE_RING_SIZE;
  if (anchorageRingCount < ANCHORAGE_RING_SIZE) anchorageRingCount++;
  lastAnchorageSampleMs = now;
  if (anchorageRingCount < 2) return;
  uint16_t newestIdx = (anchorageRingHead + ANCHORAGE_RING_SIZE - 1) % ANCHORAGE_RING_SIZE;
  uint32_t newestMs = anchorageRing[newestIdx].sampleMs;
  uint16_t spanCount = 1;
  uint16_t oldestValidIdx = newestIdx;
  for (uint16_t step = 1; step < anchorageRingCount; step++) {
    uint16_t prevIdx = (newestIdx + ANCHORAGE_RING_SIZE - step) % ANCHORAGE_RING_SIZE;
    uint16_t laterIdx = (newestIdx + ANCHORAGE_RING_SIZE - step + 1) % ANCHORAGE_RING_SIZE;
    uint32_t gap = (uint32_t)(anchorageRing[laterIdx].sampleMs - anchorageRing[prevIdx].sampleMs);
    if (gap > GAP_TOLERANCE_MS) break;  // contiguous span ends here
    oldestValidIdx = prevIdx;
    spanCount++;
  }
  uint32_t spanMs = (uint32_t)(newestMs - anchorageRing[oldestValidIdx].sampleMs);
  // Accept a window one sample short: a full 300-slot ring spans only 299 intervals
  // (~17.94 M ms), so the strict < 18 M ms check could essentially never pass.
  if (spanMs + SAMPLE_INTERVAL_MS < WINDOW_SPAN_MS) return;  // not yet 5 contiguous hours
  double sumLat = 0, sumLon = 0;
  float depthMin = 1e9f, depthMax = -1e9f, depthSum = 0.0f;
  for (uint16_t step = 0; step < spanCount; step++) {
    uint16_t idx = (newestIdx + ANCHORAGE_RING_SIZE - step) % ANCHORAGE_RING_SIZE;
    sumLat += anchorageRing[idx].lat;
    sumLon += anchorageRing[idx].lon;
    float d = anchorageRing[idx].depth_ft;
    if (d < depthMin) depthMin = d;
    if (d > depthMax) depthMax = d;
    depthSum += d;
  }
  double centroidLat = sumLat / (double)spanCount;
  double centroidLon = sumLon / (double)spanCount;
  float depthAvg = depthSum / (float)spanCount;
  float depthRange = depthMax - depthMin;
  if (depthRange < MIN_DEPTH_CHANGE_FT || depthRange > MAX_DEPTH_CHANGE_FT) return;
  if (!(depthAvg > DeepestAnchorage_Ft_AllTime)) return;
  // Swing on a local flat-earth projection: within 100 yd it matches the haversine to millimetres, without 9 soft-float
  // double libm calls per sample (300 of them were tens of ms in one control pass).
  const float nmPerDegLat = (float)(3440.065 * PI / 180.0);   // same Earth radius as calculateHaversineDistance
  const float nmPerDegLon = nmPerDegLat * (float)cos(centroidLat * PI / 180.0);
  const float maxSwingSq = (float)(MAX_SWING_NM * MAX_SWING_NM);
  for (uint16_t step = 0; step < spanCount; step++) {
    uint16_t idx = (newestIdx + ANCHORAGE_RING_SIZE - step) % ANCHORAGE_RING_SIZE;
    float dy = (float)(anchorageRing[idx].lat - centroidLat) * nmPerDegLat;
    float dx = (float)(anchorageRing[idx].lon - centroidLon) * nmPerDegLon;
    if (dx * dx + dy * dy > maxSwingSq) return;
  }
  DeepestAnchorage_Ft_AllTime = depthAvg;
}

// Single source of truth for "engine is spinning" (tach gate).
bool engineSpinning() {
  return !IgnoreRPM && !LimpHome && RPM > 100 && RPM < 20000;   // ignored tach (or Limp Home): no hours, starts or engine-on statistics (§4.8)
}

void UpdateEngineRuntime(unsigned long elapsedMillis) {
  bool engineIsRunning = engineSpinning();

  if (engineIsRunning) {
    engineRunAccumulator += elapsedMillis;

    if (engineRunAccumulator >= 1000) {
      int secondsRun = engineRunAccumulator / 1000;
      EngineRunTime += secondsRun;
      EngineRunTime_AllTime += secondsRun;

      static float cyclesFrac = 0.0f;   // carried between ticks: truncating each 2 s tick under-counted 1-3 %
      float cyc = (RPM * secondsRun) / 60.0f + cyclesFrac;
      int cyclesDelta = (int)cyc;
      cyclesFrac = cyc - (float)cyclesDelta;
      EngineCycles += cyclesDelta;
      EngineCycles_AllTime += cyclesDelta;

      // Keep the remainder milliseconds
      engineRunAccumulator %= 1000;
    }
  }

  // Engine start/stop console line. Frozen (engineWasRunning held too) while g_rpmTachMasked: an abrupt field
  // cut spikes then false-zeros the LM2907 for ~4.6 s. A phantom that ends before the mask lifts logs nothing;
  // a real stop still logs once it lifts, up to ~4.6 s late.
  if (!g_rpmTachMasked) {
    if (engineIsRunning && !engineWasRunning) {
      queueConsoleMessageF("Engine STARTED (RPM=%d)", (int)RPM);
    } else if (!engineIsRunning && engineWasRunning) {
      queueConsoleMessageF("Engine STOPPED (RPM=%d)", (int)RPM);
    }
    engineWasRunning = engineIsRunning;
  }
}
// 5-sample moving average
void getSmoothedGPS(double &smoothLat, double &smoothLon) {
  if (gpsBufferCount == 0) {
    smoothLat = LatitudeNMEA;
    smoothLon = LongitudeNMEA;
    return;
  }

  double latSum = 0;
  double lonSum = 0;
  int samplesToAverage = min(gpsBufferCount, GPS_SMOOTHING_SAMPLES);

  for (int i = 0; i < samplesToAverage; i++) {
    latSum += latBuffer[i];
    lonSum += lonBuffer[i];
  }

  smoothLat = latSum / samplesToAverage;
  smoothLon = lonSum / samplesToAverage;
}
// Call on each new GPS position
void updateGPSBuffer() {
  if (IS_STALE(IDX_LATITUDE_NMEA) || IS_STALE(IDX_LONGITUDE_NMEA)) {
    return;
  }

  // On first valid reading, pre-fill entire buffer
  if (gpsBufferCount == 0) {
    for (int i = 0; i < GPS_SMOOTHING_SAMPLES; i++) {
      latBuffer[i] = LatitudeNMEA;
      lonBuffer[i] = LongitudeNMEA;
    }
    gpsBufferCount = GPS_SMOOTHING_SAMPLES;
    gpsBufferIndex = 0;
    Serial.println("GPS buffer initialized");
    return;
  }

  latBuffer[gpsBufferIndex] = LatitudeNMEA;
  lonBuffer[gpsBufferIndex] = LongitudeNMEA;

  gpsBufferIndex = (gpsBufferIndex + 1) % GPS_SMOOTHING_SAMPLES;
}
double calculateHaversineDistance(double lat1, double lon1, double lat2, double lon2) {
  const double R = 3440.065;  // Earth's radius in nautical miles

  double lat1_rad = lat1 * PI / 180.0;
  double lat2_rad = lat2 * PI / 180.0;
  double delta_lat = (lat2 - lat1) * PI / 180.0;
  double delta_lon = (lon2 - lon1) * PI / 180.0;

  double a = sin(delta_lat / 2.0) * sin(delta_lat / 2.0) + cos(lat1_rad) * cos(lat2_rad) * sin(delta_lon / 2.0) * sin(delta_lon / 2.0);
  double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));

  return R * c;  // Distance in nautical miles
}
void UpdateSailingMetrics(unsigned long elapsedMillis) {
  bool isSailing = false;
  if (boatIsSail() && !IS_STALE(IDX_SOG_NMEA) && SOGNMEA > 0.5 && sailingEngineOff()) {
    isSailing = true;
  }

  float elapsedSeconds = elapsedMillis / 1000.0f;

  if (isSailing) {
    float elapsedDays = elapsedMillis / (1000.0f * 60.0f * 60.0f * 24.0f);

    static float sailingDaysAccumulator = 0.0f;
    sailingDaysAccumulator += elapsedDays;

    // Update when accumulated at least 0.001 days (~1.4 minutes)
    if (sailingDaysAccumulator >= 0.001f) {
      sailing_days_alltime += sailingDaysAccumulator;
      sailingDaysAccumulator = 0.0f;
      // Will be saved to NVS every 2 minutes
    }
  }

  // Powered time, not the SoC sample time: that one accrues only with a battery shunt.
  float total_operational_days = totalPoweredTime_AllTime / 86400.0f;
  if (total_operational_days > 0) {
    sailing_ratio = (sailing_days_alltime / total_operational_days) * 100.0f;
  } else {
    sailing_ratio = 0.0f;
  }
}
void UpdateWindMaximums() {
  if (!IS_STALE(IDX_APPARENT_WIND_SPEED) && ApparentWindSpeedNMEA > max_wind_speed_apparent_alltime) {
    max_wind_speed_apparent_alltime = ApparentWindSpeedNMEA;
  }
  if (!isnan(TrueWindSpeedNMEA) && TrueWindSpeedNMEA > max_wind_speed_true_alltime) {
    max_wind_speed_true_alltime = TrueWindSpeedNMEA;
  }
  // ignition-cycle watermarks (lo + hi, separate from *_alltime above)
  if (!IS_STALE(IDX_APPARENT_WIND_SPEED)) wmIgnUpdate(wmIgn_AWS, ApparentWindSpeedNMEA);
  if (!isnan(TrueWindSpeedNMEA))          wmIgnUpdate(wmIgn_TWS, TrueWindSpeedNMEA);
}

void UpdateBoardTempPressureMaximums() {
  // A BMP388 read failure can surface NaN on either channel; keep it out of the watermarks.
  if (!isnan(ambientTemp)) {
    if (ambientTemp > board_temp_max_alltime)        board_temp_max_alltime    = ambientTemp;
    if (ambientTemp < board_temp_min_alltime)        board_temp_min_alltime    = ambientTemp;
    wmIgnUpdate(wmIgn_ambient, ambientTemp);
  }
  if (!isnan(baroPressure)) {
    if (baroPressure > baro_pressure_max_alltime)    baro_pressure_max_alltime = baroPressure;
    if (baroPressure < baro_pressure_min_alltime)    baro_pressure_min_alltime = baroPressure;
    wmIgnUpdate(wmIgn_baro, baroPressure);
  }
}


float getBatteryCurrent() {
  return Bcur;  // the regulator's own shunt: a network monitor's current never feeds the SoC count, health or a loop
}

// Network battery monitor (BattMonSrc). Windows cover each cadence: VE.Direct is drained on a 2 s tick, 127508 arrives
// every 1-1.5 s, and some monitors send 127506 far slower.
static bool netStampFresh(int idx, uint32_t limMs) {
  const uint32_t ts = dataTimestamps[idx];
  return ts != 0 && (uint32_t)(millis() - ts) <= limMs;
}
bool veIsBattMonitor() { return netStampFresh(IDX_VE_SOC, 5000UL); }
bool veSocFresh() { return veIsBattMonitor() && !isnan(VictronSoc); }

// The selected monitor's own SoC (%), NAN when none is selected or it is stale / unsynced.
float netMonSocPct() {
  if (BattMonSrc == 3) return veSocFresh() ? VictronSoc : NAN;
  if (BattMonSrc == 1) return (n2kRxSoc >= 0 && netStampFresh(IDX_N2K_SOC, 10000UL)) ? (float)n2kRxSoc : NAN;
  return NAN;
}

// The selected monitor's battery current (A, + = charging), NAN when none is selected or it is stale.
float netMonCurrentA() {
  if (BattMonSrc == 3) return (veIsBattMonitor() && netStampFresh(IDX_VICTRON_CURRENT, 5000UL)) ? VictronCurrent : NAN;
  if (BattMonSrc == 1) return netStampFresh(IDX_N2K_BATT, 5000UL) ? n2kRxBattA : NAN;
  return NAN;
}

// Battery current for the minute-scale charge-stage decisions (taper exit, current rebulk), NAN when no fresh source:
// the regulator shunt when fitted, else the network monitor. fromNet says which.
float stageBattCurrentA(bool &fromNet) {
  fromNet = !HAS_BATT_SHUNT;
  if (!fromNet) return bcurFresh() ? Bcur : NAN;
  return netMonCurrentA();
}

// Power flow (CSV4 flow*): battery, alternator and battery-side solar current taken in one pass, so a reader can take
// house loads as alternator + solar - battery from one instant. NAN = not measured. src = battery source x10 (0 none,
// 1 shunt, 2 NMEA 2000 monitor, 3 VE.Direct monitor) + solar source (0 none fitted, 1 MPPT output, 2 from panel power,
// 3 fitted but unseen). solarSer = that MPPT's serial hash (veSerHash) while it is the solar source, else 0. Display only:
// nothing here feeds control.
void powerFlowSample(float &battA, float &altA, float &solarA, int &src, uint32_t &solarSer) {
  int bs = 0, ss;
  if (HAS_BATT_SHUNT && bcurFresh()) { battA = Bcur; bs = 1; }
  else { battA = netMonCurrentA(); if (!isnan(battA)) bs = (BattMonSrc == 1) ? 2 : 3; }
  altA = (altAmpsFresh() && !IgnoreAltCurrent && !LimpHome) ? MeasuredAmps : NAN;
  if (IS_SEEN(IDX_VICTRON_SOLAR) && !IS_STALE(IDX_VICTRON_SOLAR)) {
    // An MPPT's I field is its battery-side output; a port that also reads as a battery monitor (demo) has only panel power
    if (!veIsBattMonitor()) { solarA = VictronCurrent; ss = 1; }
    else { const float v = getBatteryVoltage(); solarA = (v > 1.0f) ? VictronSolarPower_W * 0.97f / v : NAN; ss = 2; }
  } else if (SolarWatts <= 0) { solarA = 0.0f; ss = 0; }
  else { solarA = NAN; ss = 3; }
  src = bs * 10 + ss;
  solarSer = (ss == 1 || ss == 2) ? veSerHash : 0u;
}

// The SoC shown and used: a selected network monitor's own, else the regulator's count off its shunt. The display
// holds the count through a short shunt gap; charge decisions (socDecisionOk) need it integrating right now.
bool socShownOk() { return BattMonSrc != 0 ? !isnan(netMonSocPct()) : (bool)HAS_BATT_SHUNT; }
bool socDecisionOk() { return BattMonSrc != 0 ? !isnan(netMonSocPct()) : (HAS_BATT_SHUNT && bcurFresh()); }
int socShownX100() {
  const float s = netMonSocPct();
  return (BattMonSrc != 0 && !isnan(s)) ? (int)lroundf(s * 100.0f) : SOC_percent;
}
float getBatteryVoltage() {
  // INA228: 20-bit, no divider drift, faster field-on. BatteryV (ADS1115) is kept only for the disagreement check.
  return IBV;
}
// Alarm battery volts (incl. the N2K Low System Voltage bit): fresh, non-ignored INA228, else the second reading,
// else none. IBV holds its last good value when the chip dies, so it is never read bare here.
bool alarmBatteryVoltage(float &v) {
  if (LimpHome) return false;
  if (!IgnoreBattVMain && ibvFresh()) { v = IBV; return true; }
  if (!IgnoreBattV2 && battVFresh()) { v = BatteryV; return true; }
  return false;
}
// Freshness of held sensor globals (§10.5 / §10.2 / §10.6): a dead sensor leaves its last good value, so consumers
// ask first. Windows are >= 2x the read interval plus margin; fake hardware is always fresh.
bool altAmpsFresh() {
  if (hardwarePresent == 0) return true;
  uint32_t ts = dataTimestamps[IDX_MEASURED_AMPS];
  return ts != 0 && (uint32_t)(millis() - ts) <= 1000UL;
}
bool battVFresh() {
  if (hardwarePresent == 0) return true;
  uint32_t ts = dataTimestamps[IDX_BATTERY_V];
  return ts != 0 && (uint32_t)(millis() - ts) <= 500UL;
}
bool ibvFresh() {   // INA228 slow mode reads every 1.1 s
  if (hardwarePresent == 0) return true;
  uint32_t ts = dataTimestamps[IDX_IBV];
  return ts != 0 && (uint32_t)(millis() - ts) <= 2500UL;
}
bool bcurFresh() {   // the INA228 shunt reading (Bcur) itself
  if (hardwarePresent == 0) return true;
  uint32_t ts = dataTimestamps[IDX_BCUR];
  return ts != 0 && (uint32_t)(millis() - ts) <= 2500UL;
}
float getTargetAmps() {
  return MeasuredAmps;
}

float getFiltV() {
  // Never use for safety checks — use IBV directly.
  return IBV_filtered;
}

// True only while the selected external battery-voltage sensor is usable. Plausibility window is the
// INA228 read's, so a garbage frame cannot move a charge stage.
static bool chargeDecisionExternalV(float &out) {
  int idx;
  switch (BatteryVoltageSource) {
    case 1:  out = n2kRxBattV;    idx = IDX_N2K_BATT;        break;
    case 3:  out = VictronVoltage; idx = IDX_VICTRON_VOLTAGE; break;
    default: return false;
  }
  if (!IS_SEEN(idx) || IS_STALE(idx)) return false;
  if (!isfinite(out)) return false;
  return (out > 5.0f) && (out < fminf(85.0f, 70.0f * ((float)SYSTEM_VOLTAGE_CLASS / 12.0f)));
}

// Battery volts for the stage DECISIONS only; every loop, protection and dynamic measurement stays on IBV/getFiltV().
// Exists for a long Regulator Ground Wire.
float getChargeDecisionVoltage() {
  if (BatteryVoltageSource == 0) return getFiltV();
  float ext;
  const bool ok = chargeDecisionExternalV(ext);
  static bool fellBack = false;
  static uint32_t lastFallbackMsgMs = 0;
  const uint32_t nowMs = millis();
  if (!ok) {
    if (!fellBack || (uint32_t)(nowMs - lastFallbackMsgMs) >= 60000UL) {
      queueConsoleMessageF("Charge decisions: %s battery voltage is unavailable, using the onboard sensor",
                           BatteryVoltageSource == 1 ? "NMEA 2000" : "Victron");
      lastFallbackMsgMs = nowMs;
    }
    fellBack = true;
    return getFiltV();
  }
  if (fellBack) {
    queueConsoleMessageF("Charge decisions: %s battery voltage is back",
                         BatteryVoltageSource == 1 ? "NMEA 2000" : "Victron");
    fellBack = false;
    lastFallbackMsgMs = nowMs;
  }
  return ext;
}

// Which sensor actually decided, for the console/log lines - the fallback reports the onboard name.
const char *chargeDecisionVoltageSourceName() {
  float ext;
  if (!chargeDecisionExternalV(ext)) return "INA228";
  return (BatteryVoltageSource == 1) ? "NMEA 2000" : "Victron";
}

// Channel 3 topology per docs/hardware/analoginputsADS1115.md:
//   3.3 V → Thermistor (R_NTC) → V_node → R_fixed (10 kΩ pulldown) → GND
//   V_node = 3.3 × R_fixed / (R_fixed + R_NTC)  →  R_NTC = R_fixed × (Vcc - V) / V
float thermistorTempC(float V_node) {
  const float Vcc = 3.3f;
  if (V_node <= 0.0f || V_node >= Vcc) return -99.0f;  // unrecoverable: divide-by-zero or rail
  float R_NTC = R_fixed * (Vcc - V_node) / V_node;
  float T0_K = T0_C + 273.15f;
  float tempK = 1.0f / ((1.0f / T0_K) + (1.0f / Beta) * log(R_NTC / R0));
  return tempK - 273.15f;
}

// ===== CheckAlarms() - Alarm monitoring and INA228 hardware protection =====
void CheckAlarms() {
  static unsigned long lastRunTime = 0;
  if (millis() - lastRunTime < 250) return;
  lastRunTime = millis();

  static bool previousAlarmState = false;
  bool currentAlarmCondition = false;
  bool outputAlarmState = false;
  const char *alarmReason = "";
  uint32_t alarmBits = 0;     // one bit per condition raised this pass (sensor faults: g_reqFaultBits << 20); Silence compares sets, since alarmReason holds only the last block's text

  // ========== ALARM TEST MODE ==========
  if (AlarmTest == 1) {
    if (alarmTestStartTime == 0) {
      alarmTestStartTime = millis();
      queueConsoleMessage("ALARM TEST: Testing buzzer for 2 seconds");
    }

    if (millis() - alarmTestStartTime < ALARM_TEST_DURATION) {
      currentAlarmCondition = true;
      alarmReason = "Alarm test active"; alarmBits |= 1UL << 0;
    } else {
      AlarmTest = 0;
      alarmTestStartTime = 0;
      queueConsoleMessage("ALARM TEST: Complete");
    }
  }

  // ========== NORMAL ALARM CHECKING ==========
  if (AlarmActivate == 1) {
    if (TempSource == 0) {
      TempToUse = AlternatorTemperatureF;
    } else if (TempSource == 1) {
      TempToUse = temperatureThermistor;
    }

    // A held reading from a dead probe must not sound for hours: the selected source must have stamped within the
    // running / at-rest poll window, and every way of running without the sensor (override, LimpHome) silences these.
    const uint32_t altTempTs = dataTimestamps[(TempSource == 0) ? IDX_ALTERNATOR_TEMP : IDX_THERMISTOR_TEMP];
    const bool altTempTrusted = !IgnoreTemperature && !LimpHome
                                && altTempTs != 0 && (millis() - altTempTs) <= (g_engineRunning ? 20000UL : 90000UL);

    static unsigned long lastTempAlarmMsgMs = 0;
    if (altTempTrusted && TempAlarm > 0 && TempToUse > TempAlarm) {
      currentAlarmCondition = true;
      alarmReason = "High alternator temperature"; alarmBits |= 1UL << 1;
      if (millis() - lastTempAlarmMsgMs >= 30000) {
        lastTempAlarmMsgMs = millis();
        queueConsoleMessageF("High alternator temperature: %.1f%s (limit: %.0f%s)",
                             dispTempF(TempToUse), dispTempUnit(), dispTempF((float)TempAlarm), dispTempUnit());
      }
    } else {
      lastTempAlarmMsgMs = 0;  // Reset so it fires immediately when condition returns
    }

    static unsigned long lastTempLowAlarmMsgMs = 0;
    // -99 is the thermistor's disconnected sentinel (Channel3V < 0.05 V — the shipping ground
    // jumper) — the stale-sensor alarm owns that case; without the guard it reads as "cold".
    if (altTempTrusted && TempAlarmLow > 0 && TempToUse != -99 && TempToUse < TempAlarmLow) {
      currentAlarmCondition = true;
      alarmReason = "Low alternator temperature"; alarmBits |= 1UL << 2;
      if (millis() - lastTempLowAlarmMsgMs >= 30000) {
        lastTempLowAlarmMsgMs = millis();
        queueConsoleMessageF("Low alternator temperature: %.1f%s (limit: %.0f%s)",
                             dispTempF(TempToUse), dispTempUnit(), dispTempF((float)TempAlarmLow), dispTempUnit());
      }
    } else {
      lastTempLowAlarmMsgMs = 0;  // Reset so it fires immediately when condition returns
    }

    // Cold-charge lockout alarm — fail-open when no battery temperature source qualifies, matching buildTickSnapshot().
    static unsigned long lastColdChargeAlarmMsgMs = 0;
    if (coldChargeLockoutEnable && isfinite(battTempActiveF) && battTempActiveF < MinChargeTempF) {
      currentAlarmCondition = true;
      alarmReason = "Battery too cold to charge"; alarmBits |= 1UL << 3;
      if (millis() - lastColdChargeAlarmMsgMs >= 30000) {
        lastColdChargeAlarmMsgMs = millis();
        queueConsoleMessageF("Cold-charge lockout: battery temperature %.1f%s (%s) below %.0f%s floor — charging disabled",
                             dispTempF(battTempActiveF), dispTempUnit(), battTempSrcName(battTempActiveSrc),
                             dispTempF(MinChargeTempF), dispTempUnit());
      }
    } else {
      lastColdChargeAlarmMsgMs = 0;  // Reset so it fires immediately when condition returns
    }

    // Hot-charge lockout alarm — measured battery source (1..4) only, matching buildTickSnapshot().
    static unsigned long lastHotChargeAlarmMsgMs = 0;
    if (hotChargeLockoutEnable == 1 && battTempActiveSrc >= 1 && battTempActiveSrc <= 4
        && isfinite(battTempActiveF) && battTempActiveF > MaxChargeTempF) {
      currentAlarmCondition = true;
      alarmReason = "Battery too hot to charge"; alarmBits |= 1UL << 4;
      if (millis() - lastHotChargeAlarmMsgMs >= 30000) {
        lastHotChargeAlarmMsgMs = millis();
        queueConsoleMessageF("Hot-charge lockout: battery temperature %.1f%s (%s) above %.0f%s ceiling — charging disabled",
                             dispTempF(battTempActiveF), dispTempUnit(), battTempSrcName(battTempActiveSrc),
                             dispTempF(MaxChargeTempF), dispTempUnit());
      }
    } else {
      lastHotChargeAlarmMsgMs = 0;
    }

    // Extra-probe high / low alarms — advisory only, never a field action.
    bool extraTempOk = tempProbeFresh(IDX_EXTRA_TEMP) && isfinite(ExtraTempF);
    static unsigned long lastExtraHiAlarmMsgMs = 0;
    if (extraTempAlarmHiEnable == 1 && extraTempOk && ExtraTempF > extraTempAlarmHiF) {
      currentAlarmCondition = true;
      alarmReason = "Extra temperature high"; alarmBits |= 1UL << 5;
      if (millis() - lastExtraHiAlarmMsgMs >= 30000) {
        lastExtraHiAlarmMsgMs = millis();
        queueConsoleMessageF("Extra temperature high: %.1f%s (limit: %.0f%s)",
                             dispTempF(ExtraTempF), dispTempUnit(), dispTempF(extraTempAlarmHiF), dispTempUnit());
      }
    } else {
      lastExtraHiAlarmMsgMs = 0;
    }
    static unsigned long lastExtraLoAlarmMsgMs = 0;
    if (extraTempAlarmLoEnable == 1 && extraTempOk && ExtraTempF < extraTempAlarmLoF) {
      currentAlarmCondition = true;
      alarmReason = "Extra temperature low"; alarmBits |= 1UL << 6;
      if (millis() - lastExtraLoAlarmMsgMs >= 30000) {
        lastExtraLoAlarmMsgMs = millis();
        queueConsoleMessageF("Extra temperature low: %.1f%s (limit: %.0f%s)",
                             dispTempF(ExtraTempF), dispTempUnit(), dispTempF(extraTempAlarmLoF), dispTempUnit());
      }
    } else {
      lastExtraLoAlarmMsgMs = 0;
    }

    // (Alternator-health is advisory-only — no audible alarm.)

    // Fast alt-current pulse-pattern fault (rectifier/stator): opt-in, default OFF until real-capture validation.
    // Sounds while a FAULT verdict is < 2 min old.
    static unsigned long lastFaFaultAlarmMsgMs = 0;
    if (faAlarmEnable && faLastFaultMs != 0 && (millis() - faLastFaultMs < 120000UL)) {
      currentAlarmCondition = true;
      alarmReason = "Alternator current pulse-pattern fault"; alarmBits |= 1UL << 7;
      if (millis() - lastFaFaultAlarmMsgMs >= 30000) {
        lastFaFaultAlarmMsgMs = millis();
        queueConsoleMessageF("Alternator current pulse-pattern fault (class k=%u) -- check rectifier/stator", faDetectLastK);
      }
    } else {
      lastFaFaultAlarmMsgMs = 0;
    }

    float currentVoltage = 0.0f;
    const bool voltOk = alarmBatteryVoltage(currentVoltage);

    static unsigned long lastVoltHighMsgMs = 0;
    if (voltOk && VoltageAlarmHigh > 0 && currentVoltage > VoltageAlarmHigh) {
      currentAlarmCondition = true;
      alarmReason = "High battery voltage"; alarmBits |= 1UL << 8;
      if (millis() - lastVoltHighMsgMs >= 30000) {
        lastVoltHighMsgMs = millis();
        queueConsoleMessageF("High battery voltage: %.2fV (limit: %.2fV)",
                             currentVoltage, VoltageAlarmHigh);
      }
    } else {
      lastVoltHighMsgMs = 0;
    }

    static unsigned long lastVoltLowMsgMs = 0;
    // The > floor rejects a disconnected/0V reading; scale it by bank class (8V on 12V → 16/32V on
    // 24/36/48V) so it stays a "sensor disconnected" floor and never sits above a real low-V alarm point.
    if (voltOk && VoltageAlarmLow > 0 && currentVoltage < VoltageAlarmLow && currentVoltage > 8.0 * SYSTEM_VOLTAGE_CLASS / 12.0f) {
      currentAlarmCondition = true;
      alarmReason = "Low battery voltage"; alarmBits |= 1UL << 9;
      if (millis() - lastVoltLowMsgMs >= 30000) {
        lastVoltLowMsgMs = millis();
        queueConsoleMessageF("Low battery voltage: %.2fV (limit: %.2fV)",
                             currentVoltage, VoltageAlarmLow);
      }
    } else {
      lastVoltLowMsgMs = 0;
    }

    static unsigned long lastSocLowMsgMs = 0;
    // socShownX100 is %×100; socInfoAvailable gates this the same way as the rebulk SoC gates
    if (socShownOk() && SocAlarmLow > 0 && socInfoAvailable && socShownX100() < SocAlarmLow * 100) {
      currentAlarmCondition = true;
      alarmReason = "Low battery state of charge"; alarmBits |= 1UL << 10;
      if (millis() - lastSocLowMsgMs >= 30000) {
        lastSocLowMsgMs = millis();
        queueConsoleMessageF("Low battery state of charge: %.1f%% (limit: %d%%)",
                             socShownX100() / 100.0f, SocAlarmLow);
      }
    } else {
      lastSocLowMsgMs = 0;
    }

    static unsigned long lastCurHighMsgMs = 0;
    if (CurrentAlarmHigh > 0 && altAmpsFresh() && !IgnoreAltCurrent && !LimpHome && MeasuredAmps > CurrentAlarmHigh) {   // never on a held or ignored reading
      currentAlarmCondition = true;
      alarmReason = "High alternator current"; alarmBits |= 1UL << 11;
      if (millis() - lastCurHighMsgMs >= 30000) {
        lastCurHighMsgMs = millis();
        queueConsoleMessageF("High alternator current: %.1fA (limit: %dA)",
                             MeasuredAmps, CurrentAlarmHigh);
      }
    } else {
      lastCurHighMsgMs = 0;
    }

    static unsigned long lastBatCurMsgMs = 0;
    if (HAS_BATT_SHUNT && bcurFresh() && MaximumAllowedBatteryAmps > 0 && abs(Bcur) > MaximumAllowedBatteryAmps) {   // never on a held reading
      currentAlarmCondition = true;
      alarmReason = "High battery current"; alarmBits |= 1UL << 12;
      if (millis() - lastBatCurMsgMs >= 30000) {
        lastBatCurMsgMs = millis();
        queueConsoleMessageF("High battery current: %.1fA (limit: %dA)",
                             abs(Bcur), MaximumAllowedBatteryAmps);
      }
    } else {
      lastBatCurMsgMs = 0;
    }
  }

  // ========== TEMP TASK FAILURE ALARM ==========
  // General-fault class: raised regardless of AlarmActivate; the output stage below still needs it.
  if (tempTaskAlarm && GeneralFaultAlarm == 1) {
    currentAlarmCondition = true;
    alarmReason = "TempTask failure — temperature monitoring lost"; alarmBits |= 1UL << 13;
    static unsigned long lastTempAlarmMsg = 0;
    if (millis() - lastTempAlarmMsg >= 30000) {
      lastTempAlarmMsg = millis();
      queueConsoleMessage("ALARM: TempTask not responding — temperature monitoring lost. Field reduced as safety measure.");
    }
  }

  // ========== TEMP DATA STALE ALARM ==========
  // Gated on the engine running (at rest TempTask polls only every 60 s) and the sensor not being ignored:
  // the same window as the 20 s field cut.
  if (AlarmActivate == 1 && GeneralFaultAlarm == 1) {
    uint32_t tempIdx = (TempSource == 0) ? IDX_ALTERNATOR_TEMP : IDX_THERMISTOR_TEMP;
    uint32_t ts = dataTimestamps[tempIdx];
    bool tempStale = g_engineRunning && !IgnoreTemperature && !LimpHome &&
                     ((ts != 0 && (millis() - ts) > 20000) ||
                      (ts == 0 && millis() > 60000));  // never-connected grace period matches tick logic
    static unsigned long lastTempStaleAlarmMsg = 0;
    if (tempStale) {
      currentAlarmCondition = true;
      alarmReason = "Temperature sensor not responding"; alarmBits |= 1UL << 14;
      if (millis() - lastTempStaleAlarmMsg >= 30000) {
        lastTempStaleAlarmMsg = millis();
        queueConsoleMessage("ALARM: No temperature reading for 20s — sensor may be disconnected.");
      }
    } else {
      lastTempStaleAlarmMsg = 0;
    }
  }

  // ========== REQUIRED-SENSOR FAULT ALARM (§3.3 as amended by §11) ==========
  // Driven by the required-fault set, not the reason holding the field off (that shows only one of two faults).
  // Owner-overridden / Not-fitted sensors never alarm. Silent at rest (engine and key off): the header line carries
  // it. General-fault class (GeneralFaultAlarm).
  if (AlarmActivate == 1 && GeneralFaultAlarm == 1) {
    static unsigned long lastSensorFaultMsgMs = 0;
    static char sensorAlarmText[240];
    const bool awake = g_engineRunning || (keyOnForAlarms() && OnOff == 1);
    if (g_reqFaultBits && awake) {
      char names[200];
      sensorFaultNames(g_reqFaultBits | (g_sensorFaultMask & (SF_ADS1115 | SF_INA228)), names, sizeof(names));
      const char *tail;
      if (g_reqFaultCount >= 2) tail = " - charging stopped";
      else                      tail = " - charging stopped until it reads again or you choose to run without it";
      snprintf(sensorAlarmText, sizeof(sensorAlarmText), "Sensor fault%s: %s%s", (g_reqFaultCount >= 2) ? "s" : "", names, tail);
      currentAlarmCondition = true;
      alarmReason = sensorAlarmText; alarmBits |= (uint32_t)g_reqFaultBits << 20;
      if (millis() - lastSensorFaultMsgMs >= 30000) {
        lastSensorFaultMsgMs = millis();
        queueConsoleMessageF("ALARM: %s. Setup > System > Run Without Failed Sensors for the options.", sensorAlarmText);
      }
    } else {
      lastSensorFaultMsgMs = 0;
    }
  }

  // ========== BATTERY TEMPERATURE LOST ALARM (§2.3) ==========
  // Only while BATT_TEMP_LOST alone holds the field off (key-off or LimpHome sounds nothing); adds the Automatic-source
  // wording to the block above. Not with a second fault present, whose combined text must stand. General-fault class.
  if (AlarmActivate == 1 && GeneralFaultAlarm == 1) {
    static unsigned long lastBattTempLostMsgMs = 0;
    if (g_battTempState == 2 && gpio4IsLow && g_fieldEventReason == REASON_BATT_TEMP_LOST && g_reqFaultCount <= 1) {
      currentAlarmCondition = true;
      alarmReason = "Battery temperature sensor not responding — charging stopped"; alarmBits |= 1UL << 15;
      if (millis() - lastBattTempLostMsgMs >= 30000) {
        lastBattTempLostMsgMs = millis();
        queueConsoleMessage(battTempSource == 0
                              ? "ALARM: No battery temperature found — charging stopped. Choose Not fitted under Setup > Battery > Battery Temperature if this boat has none."
                              : "ALARM: Battery temperature sensor not responding — charging stopped until it reports again or the source is set to Not fitted.");
      }
    } else {
      lastBattTempLostMsgMs = 0;
    }
  }

  // ========== BATTERY CURRENT LOST ALARM (§11.6, optional sensor declared present) ==========
  // The battery-current source the stages read (shunt, else network monitor) going silent alarms but never cuts:
  // charging continues on voltage (tail exit, current rebulk and, on the shunt, SoC and the charge-current limit wait).
  // Silent while the INA228 itself is the named fault, and at rest. General-fault class.
  if (AlarmActivate == 1 && GeneralFaultAlarm == 1) {
    static unsigned long lastBattCurLostMsgMs = 0;
    const bool awake = g_engineRunning || (keyOnForAlarms() && OnOff == 1);
    const bool netSrc = !HAS_BATT_SHUNT;
    const bool inaOwnsIt = !netSrc && (g_reqFaultBits & SF_BATT_V_MAIN);
    if (g_battCurState == 2 && awake && !inaOwnsIt) {
      currentAlarmCondition = true;
      alarmReason = "Battery current sensor not responding - charging continues on voltage alone"; alarmBits |= 1UL << 16;
      if (millis() - lastBattCurLostMsgMs >= 30000) {
        lastBattCurLostMsgMs = millis();
        if (netSrc) queueConsoleMessageF("ALARM: %s battery monitor not responding - the tail-current absorption exit and the current rebulk are waiting for it; charging continues on voltage alone.",
                                         (BattMonSrc == 3) ? "VE.Direct" : "NMEA 2000");
        else queueConsoleMessageF("ALARM: Battery shunt (INA228 current) not responding - %sthe tail-current absorption exit, the current rebulk and the battery charge limit are waiting for it; charging continues on voltage alone.",
                                  (BattMonSrc == 0) ? "state of charge, " : "");
      }
    } else {
      lastBattCurLostMsgMs = 0;
    }
  }

  // ===== INA228 HARDWARE OVERVOLTAGE PROTECTION =====
  // The ALERT pin pulls GPIO4 low electrically on crossing VoltageHardwareLimit, before any software; this block only
  // runs the software latch that holds the field off until confirmed clear. SLOW_ALERT: the chip compares its averaged
  // value (~4.5 ms field-on, ~1061 ms field-off), so one spike can't assert. A blip that clears before the 5 s BUSOL poll
  // still cuts the field but is never logged. New-event poll every 5 s (I2C cost); latch checks every 250 ms.

  if (INADisconnected == 0) {
    static unsigned long lastINA228Check = 0;
    uint16_t alertStatus = 0;

    // ── Latch management — runs every 250ms while latched ────────────────
    if (inaOvervoltageLatched) {
      uint32_t latchAge = millis() - inaOvervoltageTime;
      static bool earlyCheckDone = false;

      if (GeneralFaultAlarm == 1) { currentAlarmCondition = true; alarmReason = "INA228 hardware overvoltage"; alarmBits |= 1UL << 17; }   // the latch itself runs regardless

      // Periodic reminder while latch is held — every 5s to avoid spam
      static unsigned long lastOVMessage = 0;
      if (millis() - lastOVMessage >= 5000) {
        lastOVMessage = millis();
        float busV = INA.getBusVoltage();
        queueConsoleMessageF(
          "INA228 OV LATCH HELD [%lus]: busV=%.3fV limit=%.3fV | "
          "ALERT pin cut GPIO4 electrically. Field suppressed by SW latch. "
          "Checking for clear at 3s and 10s.",
          latchAge / 1000, busV, VoltageHardwareLimit);
      }

      // ── 3s early check: fast release for genuine transient spikes ────
      if (!earlyCheckDone && latchAge >= 3000) {
        earlyCheckDone = true;
        alertStatus = readINA228AlertRegister(INA.getAddress());   // the DIAG_ALRT read itself clears a latched flag
        float busV = INA.getBusVoltage();

        // I²C error (0xFFFF) → treat as "still set", hold latch (fail-safe)
        if (alertStatus != 0xFFFF && !(alertStatus & 0x0010)) {
          // Cleared — was a transient. Release latch now.
          inaOvervoltageLatched = false;
          inaOvervoltageClearedMs = millis();
          earlyCheckDone = false;
          queueConsoleMessageF(
            "INA228 OV CLEARED [3s early check]: busV=%.3fV limit=%.3fV | "
            "ALERT pin was a transient spike. SW latch released. "
            "Voltage disagreement check suppressed for %ds. "
            "Field control returning to normal path.",
            busV, VoltageHardwareLimit,
            INA_OV_DISAGREE_SUPPRESS_MS / 1000);
        } else {
          // Still set — not a transient. Wait for 10s.
          queueConsoleMessageF(
            "INA228 OV STILL ACTIVE [3s check]: busV=%.3fV limit=%.3fV | "
            "BUSOL bit still set. Sustained condition. "
            "Will recheck at 10s.",
            busV, VoltageHardwareLimit);
        }
      }

      // ── 10s definitive check ─────────────────────────────────────────
      if (inaOvervoltageLatched && latchAge >= 10000) {
        earlyCheckDone = false;
        alertStatus = readINA228AlertRegister(INA.getAddress());
        float busV = INA.getBusVoltage();

        // I²C error (0xFFFF) → treat as "still set", hold latch (fail-safe)
        if (alertStatus != 0xFFFF && !(alertStatus & 0x0010)) {
          inaOvervoltageLatched = false;
          inaOvervoltageClearedMs = millis();
          queueConsoleMessageF(
            "INA228 OV CLEARED [10s timeout]: busV=%.3fV limit=%.3fV | "
            "BUSOL bit cleared. SW latch released. "
            "Voltage disagreement check suppressed for %ds. "
            "Field control returning to normal path.",
            busV, VoltageHardwareLimit,
            INA_OV_DISAGREE_SUPPRESS_MS / 1000);
        } else {
          // Still present: restart inaOvervoltageTime so the 10 s check re-arms.
          inaOvervoltageTime = millis();
          if (GeneralFaultAlarm == 1) { currentAlarmCondition = true; alarmReason = "INA228 hardware overvoltage still present"; alarmBits |= 1UL << 17; }
          queueConsoleMessageF(
            "INA228 OV SUSTAINED [10s check]: busV=%.3fV limit=%.3fV | "
            "BUSOL bit still set. Latch held. Will recheck in 10s.",
            busV, VoltageHardwareLimit);
        }
      }
    }

    // ── New event detection — throttled to every 5s ───────────────────
    // ALERT already cut GPIO4; the latch keeps the field off even if ALERT deasserts quickly.
    if (millis() - lastINA228Check >= 5000) {
      lastINA228Check = millis();
      alertStatus = readINA228AlertRegister(INA.getAddress());

      // I²C error (0xFFFF) → skip detection this tick (avoid false-positive OV latch)
      if (alertStatus != 0xFFFF && (alertStatus & 0x0010)) {
        if (!inaOvervoltageLatched) {
          inaOvervoltageLatched = true;
          inaOvervoltageTime = millis();
          if (GeneralFaultAlarm == 1) { currentAlarmCondition = true; alarmReason = "INA228 hardware overvoltage"; alarmBits |= 1UL << 17; }

          float busV = INA.getBusVoltage();

          // busV is a post-event averaged reading, lower than the peak the hardware caught.
          queueConsoleMessageF(
            "INA228 HARDWARE ALERT PIN FIRED: busV(avg)=%.3fV limit=%.3fV | "
            "GPIO4 was cut electrically by ALERT pin before this message. "
            "SLOW_ALERT active: trigger used the chip's averaged value (~4.5ms in fast charging mode). "
            "SW latch engaged. Disagreement check suppressed for %ds.",
            busV, VoltageHardwareLimit,
            INA_OV_DISAGREE_SUPPRESS_MS / 1000);
        }
      }
    }
  }

  // ========== MANUAL LATCH RESET ==========
  if (ResetAlarmLatch == 1) {
    alarmLatch = false;
    alarmLatchReal = false;
    g_alarmLatchKeep = 0;
    ResetAlarmLatch = 0;
    queueConsoleMessage("ALARM LATCH: Manually reset");
  }

  // ========== LATCHING LOGIC ==========
  if (AlarmLatchEnabled == 1) {
    if (currentAlarmCondition) {
      alarmLatch = true;
    }
    outputAlarmState = alarmLatch;
  } else {
    outputAlarmState = currentAlarmCondition;
  }
  // The INA228 block above reads the real chip in demo too: its overvoltage latch is real and outlives the exit
  if (demoSeal && AlarmLatchEnabled == 1 && (alarmBits & (1UL << 17))) alarmLatchReal = true;
  // Retained copy for the next software reset; in demo only the latch's real part, never one from simulated readings.
  g_alarmLatchKeep = (demoSeal ? alarmLatchReal : alarmLatch) ? ALARM_LATCH_KEEP_TAG : 0;

  // ========== SILENCE ==========
  // Silence (the buzzer is continuous) mutes the condition sounding now. Clears after 10 s with nothing sounding (a held
  // latch included) or when a condition outside the silenced set is raised. A latch whose condition ended (no bits)
  // stays silenced until Reset Latch.
  if (SilenceAlarm == 1) {
    SilenceAlarm = 0;
    if (outputAlarmState && AlarmActivate == 1) {
      alarmSilenced = true;
      alarmSilencedBits = alarmBits;
      queueConsoleMessageF("ALARM SILENCED: %s (sounds again for a different condition)", alarmReason[0] ? alarmReason : "latched alarm");
    }
  }
  // 10 s hold: threshold alarms have no hysteresis, so one 250 ms pass under the line would end the silence.
  static uint32_t alarmQuietSinceMs = 0;
  if (outputAlarmState) alarmQuietSinceMs = 0;
  else if (alarmQuietSinceMs == 0) alarmQuietSinceMs = millis() ? millis() : 1;
  const bool quietHeld = !outputAlarmState && (uint32_t)(millis() - alarmQuietSinceMs) >= 10000UL;
  if (alarmSilenced && (quietHeld || AlarmActivate != 1 || (alarmBits & ~alarmSilencedBits) != 0)) {
    alarmSilenced = false;
    alarmSilencedBits = 0;
  }
  // A Silence in force rides the retained latch, or the restart would start the buzzer again for the same alarm. Not in
  // demo: its Silence acts on simulated alarms.
  if (alarmSilenced && !demoSeal && g_alarmLatchKeep == ALARM_LATCH_KEEP_TAG) g_alarmLatchKeep = ALARM_LATCH_KEEP_MUTED_TAG;

  // ========== FINAL OUTPUT CONTROL ==========
  bool finalOutput = false;
  bool armedOutput = false;   // what would sound with no Silence in force
  if (AlarmTest == 1) {
    finalOutput = true;  // Force HIGH regardless of alarm state — test drives output directly
  } else if (AlarmActivate == 1) {
    armedOutput = outputAlarmState;
    finalOutput = outputAlarmState && !alarmSilenced;
  }

  digitalWrite(21, finalOutput ? HIGH : LOW);
  alarmOutputState = finalOutput;           // Keep shared state in sync
  Alarm_Status = finalOutput ? 1 : (armedOutput ? 2 : 0);  // 2 = condition present, buzzer silenced

  // ========== CONSOLE MESSAGING ==========
  if (currentAlarmCondition != previousAlarmState) {
    if (currentAlarmCondition) {
      queueConsoleMessageF("ALARM ACTIVATED: %s", alarmReason);
    } else if (AlarmLatchEnabled == 0) {
      queueConsoleMessage("ALARM CLEARED");
    }
    previousAlarmState = currentAlarmCondition;
  }
}


// Boot/reset cause for the console boot line; esp_reset_reason() is constant for the session, so read lazily.
const char *resetReasonName() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_SW:        return REBOOT_WHY_NAME[g_bootRebootWhy];
    case ESP_RST_DEEPSLEEP: return "deep-sleep wake";
    case ESP_RST_EXT:       return "external";
    case ESP_RST_TASK_WDT:  return "task watchdog";
    case ESP_RST_PANIC:     return "panic/crash";
    case ESP_RST_BROWNOUT:  return "brownout";
    case ESP_RST_INT_WDT:   return "interrupt watchdog";
    case ESP_RST_WDT:       return "other watchdog";
    case ESP_RST_SDIO:      return "SDIO";
    case ESP_RST_PWR_GLITCH: return "power glitch";
    case ESP_RST_CPU_LOCKUP: return "CPU lockup";
    case ESP_RST_USB:       return "USB";
    case ESP_RST_JTAG:      return "JTAG";
    case ESP_RST_EFUSE:     return "eFuse error";
    case ESP_RST_UNKNOWN:   return "indeterminate";
    default:                return "unrecognized code";
  }
}

void logDashboardValues() {
  static unsigned long lastDashboardLog = 0;
  if (millis() - lastDashboardLog >= 300000) {  // Every 5 min — periodic time/context anchor
    lastDashboardLog = millis();
    // No shunt: Bcur floats and SOC_percent is a frozen NVS value, so print "n/a" rather than numbers a
    // log reader would take as measurements.
    char socStr[8], bcurStr[12];
    if (socShownOk()) snprintf(socStr, sizeof(socStr), "%d%%", socShownX100() / 100);
    else strncpy(socStr, "n/a", sizeof(socStr));
    if (HAS_BATT_SHUNT) snprintf(bcurStr, sizeof(bcurStr), "%.1fA", Bcur);
    else strncpy(bcurStr, "n/a", sizeof(bcurStr));
    // (int)NAN prints 2147483647 on this core; absent probe / out-of-range amps sensor read "n/a", and so does a
    // reading the owner ignores (Run Without Failed Sensors, or every one in Limp Home).
    char ibvStr[12], altIStr[12], altTStr[12], rpmStr[12];
    if (!IgnoreBattVMain && !LimpHome && ibvFresh()) snprintf(ibvStr, sizeof(ibvStr), "%.2fV", IBV);
    else                                             strncpy(ibvStr, "n/a", sizeof(ibvStr));
    unsigned long ampsTs = dataTimestamps[IDX_MEASURED_AMPS];
    if (!IgnoreAltCurrent && !LimpHome && ampsTs != 0 && millis() - ampsTs <= 10000)
      snprintf(altIStr, sizeof(altIStr), "%.1fA", MeasuredAmps);
    else
      strncpy(altIStr, "n/a", sizeof(altIStr));
    if (!IgnoreTemperature && !LimpHome && isfinite(TempToUse) && TempToUse != -99)   // the owner's selected alternator probe
      snprintf(altTStr, sizeof(altTStr), "%d°F", (int)TempToUse);
    else
      strncpy(altTStr, "n/a", sizeof(altTStr));
    if (!IgnoreRPM && !LimpHome) snprintf(rpmStr, sizeof(rpmStr), "%d", (int)RPM);
    else                         strncpy(rpmStr, "n/a", sizeof(rpmStr));
    queueConsoleMessageF("DASHBOARD: IBV=%s SoC=%s AltI=%s BattI=%s AltT=%s RPM=%s",
                         ibvStr, socStr, altIStr, bcurStr, altTStr, rpmStr);
  }
}

// ===== Temperature-compensated zero correction (ZERO_DRIFT_TEMPCOMP_SPEC.md) ==================
// The zero-drift log is the data source; the daily fit builds a line zero(T)=c+b·(T−T_REF),
// EMA-smoothed across days, and the live correction is clamped to ±3 A.

// ZFitResult (one regression's output) is declared in Xregulator.ino so Arduino's auto-generated
// prototype for zeroFitRegress can see the return type.

// Least-squares zero (A) vs one sensor's temp, newest→oldest, x-centered at T_REF so the intercept IS c. Stops
// at the first block with enough points AND a >30 °F span: the freshest data with the required spread.
static ZFitResult zeroFitRegress(int sensor, uint32_t nowEpoch) {
  ZFitResult res; res.ok = false; res.c = res.b = res.r2 = res.residRms = res.span = 0.0f; res.n = 0;
  if (!zeroLogRing || zeroLogCount == 0) return res;
  double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
  uint32_t n = 0;
  float tmin = 1e30f, tmax = -1e30f;
  for (uint16_t k = 0; k < zeroLogCount; k++) {
    uint16_t idx = (uint16_t)((zeroLogHead + ZEROLOG_RING_SIZE - 1 - k) % ZEROLOG_RING_SIZE);
    ZeroLogRecord &r = zeroLogRing[idx];
    if (nowEpoch > 0 && r.epoch > 0 && (nowEpoch - r.epoch) > ZFIT_MAX_LOOKBACK_S) break;  // 30-day cap
    int16_t traw = (sensor == ZF_BOARD) ? r.boardTempFx10 : r.altTempFx10;
    if (traw == ZEROLOG_TEMP_BLANK) continue;              // that sensor absent for this record
    if (isnan(r.amps) || isinf(r.amps)) continue;
    float T = traw / 10.0f;
    double x = (double)T - ZFIT_T_REF;
    double y = (double)r.amps;
    sx += x; sy += y; sxx += x * x; sxy += x * y; syy += y * y; n++;
    if (T < tmin) tmin = T;
    if (T > tmax) tmax = T;
    if (n >= ZFIT_MIN_POINTS && (tmax - tmin) >= ZFIT_MIN_SPAN_F) break;  // latest sufficient spread
  }
  if (n < ZFIT_MIN_POINTS || (tmax - tmin) < ZFIT_MIN_SPAN_F) return res;
  double denom = (double)n * sxx - sx * sx;
  if (fabs(denom) < 1e-9) return res;                      // temperature didn't actually vary
  double b = ((double)n * sxy - sx * sy) / denom;
  double c = (sy - b * sx) / (double)n;                    // intercept at x=0 → zero at T_REF
  double ssRes = syy - c * sy - b * sxy;                   // LS identity (normal-equation shortcut)
  if (ssRes < 0) ssRes = 0;
  double ssTot = syy - sy * sy / (double)n;
  double r2 = (ssTot > 1e-12) ? (1.0 - ssRes / ssTot) : 0.0;
  if (r2 < 0) r2 = 0; else if (r2 > 1) r2 = 1;
  res.ok = true;
  res.c = (float)c; res.b = (float)b; res.r2 = (float)r2;
  res.residRms = (float)sqrt(ssRes / (double)n);
  res.span = tmax - tmin; res.n = (uint16_t)n;
  return res;
}

// Median c and b across the daily-fit history ring (for the outlier gate).
static void zeroFitMedians(float *cMed, float *bMed) {
  static float (&cs)[ZFIT_HIST_SIZE] = PsramPlace::make<float[ZFIT_HIST_SIZE]>();    // static: keep off the loop stack
  static float (&bs)[ZFIT_HIST_SIZE] = PsramPlace::make<float[ZFIT_HIST_SIZE]>();
  uint16_t m = zeroFitHistCount;
  for (uint16_t i = 0; i < m; i++) {
    uint16_t idx = (zeroFitHistCount < ZFIT_HIST_SIZE) ? i
                   : (uint16_t)((zeroFitHistHead + i) % ZFIT_HIST_SIZE);
    cs[i] = zeroFitHist[idx].c; bs[i] = zeroFitHist[idx].b;
  }
  for (uint16_t i = 1; i < m; i++) { float k = cs[i]; int j = i - 1; while (j >= 0 && cs[j] > k) { cs[j + 1] = cs[j]; j--; } cs[j + 1] = k; }
  for (uint16_t i = 1; i < m; i++) { float k = bs[i]; int j = i - 1; while (j >= 0 && bs[j] > k) { bs[j + 1] = bs[j]; j--; } bs[j + 1] = k; }
  *cMed = cs[m / 2]; *bMed = bs[m / 2];
}

static void zeroFitPushHistory(uint32_t epoch, float c, float b, float r2, uint16_t sensor, uint16_t n) {
  if (!zeroFitHist) return;
  ZeroFitRecord &h = zeroFitHist[zeroFitHistHead];
  h.epoch = epoch; h.c = c; h.b = b; h.r2 = r2; h.sensor = sensor; h.n = n;
  zeroFitHistHead = (zeroFitHistHead + 1) % ZFIT_HIST_SIZE;
  if (zeroFitHistCount < ZFIT_HIST_SIZE) zeroFitHistCount++;
}

// Boot: alloc the history ring in PSRAM and restore /zerofit.bin (the live equation comes from NVS in loadNVSData).
void zeroFitInit() {
  if (!zeroFitHist) {
    zeroFitHist = (ZeroFitRecord *)ps_malloc(ZFIT_HIST_SIZE * sizeof(ZeroFitRecord));
    if (!zeroFitHist) { Serial.println("FATAL: zeroFitHist ps_malloc failed"); return; }
    memset(zeroFitHist, 0, ZFIT_HIST_SIZE * sizeof(ZeroFitRecord));
  }
  zeroBasisA = AlternatorCOffset;
  uint32_t uw = 0;
  const bool hadFile = fsExists(ZFIT_PATH);
  uint32_t n = readPsramBlob(ZFIT_PATH, ZFIT_MAGIC, ZFIT_VER,
                             zeroFitHist, sizeof(ZeroFitRecord), ZFIT_HIST_SIZE, &uw, false);
  if (hadFile && n == 0) {
    // History discarded (version bump or corrupt file): the NVS equation was fitted from it, so it is cleared
    // too. loadNVSData already ran, so the clear sticks and the next NVS flush writes it.
    zfValid = 0; zfC = 0.0f; zfB = 0.0f; zfR2 = 0.0f; zfSensor = ZF_BOARD;
    zfLastEpoch = 0; zfFlipStreak = 0; zfFlipPending = ZF_BOARD;
    DynamicAltCurrentZero = 0.0f;
    Serial.println("zeroFitInit: history discarded, live zero equation cleared");
  }
  zeroFitHistCount = (uint16_t)n;
  zeroFitHistHead  = (n >= ZFIT_HIST_SIZE) ? 0 : (uint16_t)n;
  prev_zeroFitHistHead = zeroFitHistHead;
  zeroFitShiftAmps(zeroBasisFromWord(uw) - zeroBasisA);
  if (n > 0) Serial.printf("zeroFitInit: restored %u fits\n", (unsigned)n);
}

// Persist the history ring to LittleFS (field-off only — caller guarantees it). Mirrors dumpZeroLog.
void dumpZeroFit() {
  if (!zeroFitHist || zeroFitHistCount == 0) return;
  uint16_t startIdx = (zeroFitHistCount < ZFIT_HIST_SIZE) ? 0 : zeroFitHistHead;
  uint32_t n = writePsramBlob(ZFIT_PATH, ZFIT_MAGIC, ZFIT_VER, zeroBasisWord(zeroBasisA),
                              zeroFitHist, sizeof(ZeroFitRecord),
                              ZFIT_HIST_SIZE, startIdx, zeroFitHistCount);
  if (n > 0) prev_zeroFitHistHead = zeroFitHistHead;
}

// The once-per-day math. Returns true when a fit was accepted (blended or seeded), false when it
// held the last equation (no sufficient spread / too noisy / outlier). Caller has confirmed off.
bool zeroFitCompute() {
  if (!zeroLogRing || zeroLogCount == 0) return false;
  uint32_t nowEpoch = (uint32_t)getCurrentTimestamp();

  ZFitResult fb = zeroFitRegress(ZF_BOARD, nowEpoch);
  ZFitResult fa = zeroFitRegress(ZF_ALT,   nowEpoch);
  if (!fb.ok && !fa.ok) return false;                     // no >30 °F spread on either sensor → hold

  // Auto-pick the better-correlated sensor among those with a valid block.
  int cand; ZFitResult best;
  if (fb.ok && fa.ok) { if (fa.r2 > fb.r2) { cand = ZF_ALT; best = fa; } else { cand = ZF_BOARD; best = fb; } }
  else if (fb.ok)     { cand = ZF_BOARD; best = fb; }
  else                { cand = ZF_ALT;   best = fa; }

  // Residual-noise gate — passes a clean flat fit (which R² would wrongly reject), blocks scatter.
  if (best.residRms > ZFIT_MAX_RESID_A) {
    queueConsoleMessageF("Zero-fit: held (residual %.2fA > %.2fA)", best.residRms, ZFIT_MAX_RESID_A);
    return false;
  }

  // Sticky sensor: flip only after the other sensor wins by margin for N consecutive fits.
  bool flip = false;
  if (zfValid && cand != zfSensor) {
    ZFitResult cur = (zfSensor == ZF_BOARD) ? fb : fa;
    float curR2 = cur.ok ? cur.r2 : -1.0f;
    if (best.r2 - curR2 > ZFIT_FLIP_MARGIN) {
      if (zfFlipPending == cand) zfFlipStreak++;
      else { zfFlipPending = cand; zfFlipStreak = 1; }
      if (zfFlipStreak >= ZFIT_FLIP_DAYS) flip = true;
    } else {
      zfFlipStreak = 0;
    }
    if (!flip) {
      if (!cur.ok) return false;                          // stay put but current sensor has no spread → hold
      cand = zfSensor; best = cur;
    }
  } else {
    zfFlipStreak = 0; zfFlipPending = cand;
  }

  // Outlier reject vs history median (arms once enough history exists). Not on a flip: the history belongs to the
  // other sensor, whose c and b sit on a different temperature axis, and a rejected flip retried and failed forever.
  if (!flip && zeroFitHistCount >= ZFIT_OUTLIER_MINHIST) {
    float cMed, bMed; zeroFitMedians(&cMed, &bMed);
    if (fabsf(best.c - cMed) > ZFIT_OUTLIER_C_A || fabsf(best.b - bMed) > ZFIT_OUTLIER_B) {
      queueConsoleMessageF("Zero-fit: outlier held (c=%.2f med=%.2f b=%.3f med=%.3f)",
                           best.c, cMed, best.b, bMed);
      return false;
    }
  }

  // Seed (first fit or a sensor flip) or confidence-weighted EMA blend. Weight omits R² on purpose
  // so a flat offset still converges; span + point-count set how hard a good day pulls.
  bool seed = (!zfValid) || flip;
  if (seed) {
    zfC = best.c; zfB = best.b;
    if (flip) { zeroFitHistCount = 0; zeroFitHistHead = 0; prev_zeroFitHistHead = 0xFFFF; }  // history is per-sensor
  } else {
    float w = ZFIT_ALPHA * fminf(1.0f, best.span / 60.0f) * fminf(1.0f, best.n / 100.0f);
    if (w > ZFIT_W_MAX) w = ZFIT_W_MAX;
    zfC = (1.0f - w) * zfC + w * best.c;
    zfB = (1.0f - w) * zfB + w * best.b;
  }
  zfSensor = cand; zfR2 = best.r2; zfValid = 1; zfLastEpoch = nowEpoch;
  if (flip) { zfFlipStreak = 0; zfFlipPending = cand; }

  zeroFitPushHistory(nowEpoch, best.c, best.b, best.r2, (uint16_t)cand, best.n);
  dumpZeroFit();                                           // field-off guaranteed by caller
  queueConsoleMessageF("Zero-fit: %s c=%.3fA b=%.4fA/F R2=%.2f N=%u span=%.0fF",
                       (cand == ZF_ALT ? "alt" : "board"), zfC, zfB, zfR2, (unsigned)best.n, best.span);
  return true;
}

// Daily fit at most 1x/24 h with the engine off and the field settled-cut; DynamicAltCurrentZero updates every pass.
void zeroFitService() {
  uint32_t now = millis();

  static uint32_t nextComputeMs = 0;                      // 0 → first attempt as soon as everything's off. Under the
                                                          // signed compare below that only holds while uptime < 24.8 d;
                                                          // reachable only if the field never rested once in 24.8 days.
  // fieldCutSettled, not the duty-based fieldActiveStatus: duty 0 with GPIO4 high (solar holding the bus, or a dead or
  // ignored tach reading 0 RPM) would run both regressions and a LittleFS write inside a live control pass.
  bool everythingOff = (RPM < 200) && fieldCutSettled(0);
  if ((int32_t)(now - nextComputeMs) >= 0 && everythingOff) {  // signed-delta compare survives the millis() rollover
    bool accepted = zeroFitCompute();
    nextComputeMs = now + (accepted ? ZFIT_INTERVAL_MS : ZFIT_RETRY_MS);  // retry sooner if it held
  }

  // Live correction, recomputed every loop (cheap). Uses the chosen sensor's live temperature.
  // An owner-ignored alternator probe (or Limp Home) is unknown, as in the zero log; the board sensor has no override.
  float Tlive = (zfSensor == ZF_ALT) ? ((IgnoreTemperature || LimpHome) ? NAN : (float)AlternatorTemperatureF) : ambientTemp;
  float corr;
  if (!zfValid)                          corr = 0.0f;
  else if (isnan(Tlive) || isinf(Tlive)) corr = zfC;                       // temp unknown → offset only
  else                                   corr = zfC + zfB * (Tlive - ZFIT_T_REF);
  DynamicAltCurrentZero = constrain(corr, -ZFIT_CLAMP_A, ZFIT_CLAMP_A);
}

// AlternatorCOffset change: the log stores raw minus the offset, so recorded rows (and the fit history, whose
// median is the outlier gate) shift with it or the 30-day fit straddles the seam. zfC is not touched here: an offset
// set from a reading with the correction subtracted leaves future rows where it predicts, and one set with the
// correction off moves zfC in zeroCorrFollowOffset. Flash follows at the next field-off flush, never here (Apply
// runs engine-on). Core 1 only: the boot loaders (file header basis vs the live offset) and zeroLogService
// (zeroBasisA vs the live offset).
void zeroLogShiftAmps(float delta) {
  if (delta == 0.0f || !isfinite(delta) || !zeroLogRing) return;
  for (uint16_t i = 0; i < zeroLogCount; i++) zeroLogRing[i].amps += delta;   // count == ring size once wrapped
  zeroLogFileRecords = 0;         // the file holds the old level: the next flush compacts the whole ring
  prev_zeroLogHead   = 0xFFFF;
}
void zeroFitShiftAmps(float delta) {
  if (delta == 0.0f || !isfinite(delta) || !zeroFitHist) return;
  for (uint16_t i = 0; i < zeroFitHistCount; i++) zeroFitHist[i].c += delta;
  prev_zeroFitHistHead = 0xFFFF;  // flagged for the next field-off flush
}
// An owner offset change made with the correction out of the reading (`delta` = old offset - new, the rows' shift):
// zfC moves with the rows, so turning the correction on later is right at once instead of re-learning for days.
// Web task: written with the offset, not at the next field-off save, so a power cut cannot leave the pair split.
void zeroCorrFollowOffset(float delta) {
  if (!zfValid || delta == 0.0f || !isfinite(delta)) return;
  zfC += delta;
  const float c = zfC;   // a copy: the loop's zero fit writes zfC (bad-checksum blobs, see putBlob in saveNVSDataFull)
  nvs_handle_t h;
  if (nvs_open("storage", NVS_READWRITE, &h) == ESP_OK) {
    nvs_set_blob(h, "ZFitC", &c, sizeof(float));
    nvs_commit(h);
    nvs_close(h);
  }
  queueConsoleMessageF("Zero correction: learned offset moved %+.2f A with the current offset (correction off)", delta);
}
// Reset Zero, web task: the cleared equation goes to NVS with the press, since the field-off save that would carry it
// can be an engine run away. handleAltZeroReset() clears RAM and the history file on the loop.
void zeroFitClearNvs() {
  const float z = 0.0f;
  nvs_handle_t h;
  if (nvs_open("storage", NVS_READWRITE, &h) != ESP_OK) return;
  nvs_set_i32(h, "ZFitValid", 0);
  nvs_set_i32(h, "ZFitSensor", ZF_BOARD);
  nvs_set_blob(h, "ZFitC", &z, sizeof(float));
  nvs_set_blob(h, "ZFitB", &z, sizeof(float));
  nvs_set_blob(h, "ZFitR2", &z, sizeof(float));
  nvs_set_u32(h, "ZFitEpoch", 0);
  nvs_commit(h);
  nvs_close(h);
}

void handleAltZeroReset() {
  if (ResetDynamicAltZero == 1) {
    DynamicAltCurrentZero = 0.0f;
    zfValid = 0; zfC = 0.0f; zfB = 0.0f; zfR2 = 0.0f; zfSensor = ZF_BOARD;
    zfLastEpoch = 0; zfFlipStreak = 0; zfFlipPending = ZF_BOARD;
    zeroFitHistCount = 0; zeroFitHistHead = 0; prev_zeroFitHistHead = 0xFFFF;
    fsTakeLock();
    LittleFS.remove(ZFIT_PATH);  // raw call — fsExists() would re-take the non-recursive fsMutex and block 5 s
    fsReleaseLock();
    ResetDynamicAltZero = 0;  // Clear the momentary flag
    queueConsoleMessage("Zero correction: learned fit + history cleared");
  }
}
void calculateChargeTimes() {
  static unsigned long lastCalcTime = 0;
  unsigned long now = millis();
  if (now - lastCalcTime < INA_SLOW_INTERVAL_MS) return;
  lastCalcTime = now;

  // The shunt, else the selected network monitor, with the SoC shown; either one unknown leaves both times unknown.
  bool fromNet;
  const float currentAmps = stageBattCurrentA(fromNet);
  if (isnan(currentAmps) || !socShownOk()) {
    timeToFullChargeMin = -999;
    timeToFullDischargeMin = -999;
    return;
  }
  const float currentSoC = socShownX100() / 100.0f;

  if (currentAmps > 0.01) {  // charging
    float remainingCapacity = BatteryCapacity_Ah * (100.0 - currentSoC) / 100.0;
    timeToFullChargeMin = (int)(remainingCapacity / currentAmps * 60.0);
    timeToFullDischargeMin = -999;           // Not applicable while charging
  } else if (currentAmps < -0.01) {          // discharging
    float availableCapacity = BatteryCapacity_Ah * currentSoC / 100.0;
    timeToFullDischargeMin = (int)(availableCapacity / (-currentAmps) * 60.0);
    timeToFullChargeMin = -999;  // Not applicable while discharging
  } else {
    // No significant current flow
    timeToFullChargeMin = -999;
    timeToFullDischargeMin = -999;
  }
}
// The displayed lives follow the stored wear: run at boot load, on every engine-off pass (a manual life set while
// parked), and after each accrual.
static void deriveAltLifePercents() {
  InsulationLifePercent = (1.0f - CumulativeInsulationDamage) * 100.0f;
  GreaseLifePercent = (1.0f - CumulativeGreaseDamage) * 100.0f;
  BrushLifePercent = (1.0f - CumulativeBrushDamage) * 100.0f;
}
void calculateThermalStress() {
  unsigned long now = millis();

  if (lastThermalUpdateTime == 0) {
    lastThermalUpdateTime = now;
    return;  // Skip first calculation
  }

  if (now - lastThermalUpdateTime < THERMAL_UPDATE_INTERVAL) {
    return;
  }

  if (RPM < 0.0f || RPM > 10000.0f || isnan(RPM) || isinf(RPM)) {
    return;  // Invalid RPM
  }

  // Wear accrues only while the alternator turns: the 10,000 h life caps (RPM floored at 100) would otherwise wear a
  // parked unit to 0 % in ~14 months. The clock still advances so the next run isn't charged for the gap.
  // alternatorIsOn covers an ignored tach.
  if (!engineSpinning() && !alternatorIsOn) {
    lastThermalUpdateTime = now;
    deriveAltLifePercents();
    return;
  }
  // An owner-ignored alternator temperature is no basis for wear; the clock advances so the gap is never charged later.
  if (IgnoreTemperature || LimpHome) {
    lastThermalUpdateTime = now;
    deriveAltLifePercents();
    return;
  }


  if (now - lastThermalUpdateTime < THERMAL_UPDATE_INTERVAL) {
    return;
  }

  if (isnan(TempToUse) || isinf(TempToUse)) {
    return;  // Temperature sensor not initialized yet
  }

  // DS18B20 valid range: -67°F to +257°F
  if (TempToUse < -67.0f || TempToUse > 257.0f) {
    return;
  }

  float elapsedSeconds = (now - lastThermalUpdateTime) / 1000.0f;
  lastThermalUpdateTime = now;

  float T_winding_F = TempToUse + WindingTempOffset;
  float T_bearing_F = TempToUse + WindingTempOffset;  // temporarily using same offset for simplicity until we see how this thing works
  float T_brush_F = TempToUse + WindingTempOffset;    // temporarily using same offset for simplicity until we see how this thing works

  // Sanity check component temperatures (allow some headroom for offset)
  if (T_winding_F < -100.0f || T_winding_F > 400.0f || T_bearing_F < -100.0f || T_bearing_F > 400.0f || T_brush_F < -100.0f || T_brush_F > 400.0f) {
    return;  // Don't accumulate damage from obviously bad readings
  }

  float Alt_RPM = RPM * PulleyRatio;

  // Calculate individual component lives
  float T_winding_K = (T_winding_F - 32.0f) * 5.0f / 9.0f + 273.15f;
  float L_insul = L_REF_INSUL * exp(EA_INSULATION / BOLTZMANN_K * (1.0f / T_winding_K - 1.0f / T_REF_K));
  L_insul = min(L_insul, 10000.0f);

  float L_grease_base = L_REF_GREASE * pow(0.5f, (T_bearing_F - 158.0f) / 18.0f);
  float L_grease = L_grease_base * (6000.0f / max(Alt_RPM, 100.0f));
  L_grease = min(L_grease, 10000.0f);

  float temp_factor = 1.0f + 0.0025f * (T_brush_F - 150.0f);
  float L_brush = (L_REF_BRUSH * 6000.0f / max(Alt_RPM, 100.0f)) / max(temp_factor, 0.1f);
  L_brush = min(L_brush, 10000.0f);

  // Calculate damage rates (damage per hour)
  float insul_damage_rate = 1.0f / L_insul;
  float grease_damage_rate = 1.0f / L_grease;
  float brush_damage_rate = 1.0f / L_brush;

  float hours_elapsed = elapsedSeconds / 3600.0f;
  CumulativeInsulationDamage += insul_damage_rate * hours_elapsed;
  CumulativeGreaseDamage += grease_damage_rate * hours_elapsed;
  CumulativeBrushDamage += brush_damage_rate * hours_elapsed;

  CumulativeInsulationDamage = constrain(CumulativeInsulationDamage, 0.0f, 1.0f);
  CumulativeGreaseDamage = constrain(CumulativeGreaseDamage, 0.0f, 1.0f);
  CumulativeBrushDamage = constrain(CumulativeBrushDamage, 0.0f, 1.0f);

  deriveAltLifePercents();

  // Calculate predicted life hours (minimum of current rates)
  float min_damage_rate = max({ insul_damage_rate, grease_damage_rate, brush_damage_rate });
  PredictedLifeHours = 1.0f / min_damage_rate;

  if (PredictedLifeHours > 5000.0f) {
    LifeIndicatorColor = 0;  // Green
  } else if (PredictedLifeHours > 1000.0f) {
    LifeIndicatorColor = 1;  // Yellow
  } else {
    LifeIndicatorColor = 2;  // Red
  }
}


//INA228 functions to compensate for lack of library features related to ALERT pin
uint16_t readINA228AlertRegister(uint8_t i2cAddress) {
  Wire.beginTransmission(i2cAddress);
  Wire.write(0x0B);                                     // DIAG_ALRT register
  if (Wire.endTransmission(false) != 0) return 0xFFFF;  // keep repeated start
  if (Wire.requestFrom(i2cAddress, (uint8_t)2) != 2) return 0xFFFF;
  const uint8_t hi = Wire.read();   // two statements: the operands of | are unsequenced
  const uint8_t lo = Wire.read();
  return ((uint16_t)hi << 8) | lo;
}
// Never the library setters: each is a read-modify-write whose failed read returns 0, writing MODE 0 (shutdown)
bool inaWriteAdcConfig(uint16_t word) {
  const uint8_t addr = INA.getAddress();
  Wire.beginTransmission(addr);
  Wire.write(0x01);
  Wire.write((uint8_t)(word >> 8));
  Wire.write((uint8_t)(word & 0xFF));
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(addr);
  Wire.write(0x01);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)2) != 2) return false;
  const uint8_t hi = Wire.read();
  const uint8_t lo = Wire.read();
  return (((uint16_t)hi << 8) | lo) == word;
}

// ===== Battery wear record (BatteryWear, Xregulator.ino) =====
// Box edges; a value equal to an edge falls in the box above it. batteryWearJson() prints these tables with the data.
// Voltage boxes are 0.1 V where damage rates climb steeply (13-17 V): with the per-box average voltage, a damage rate
// growing e-fold per 0.1 V comes out within about 4 % of the full trace (simulated 2026-11-11).
static const float BW_V_EDGES_12V[BW_V_BINS - 1] = {
  10.5f, 11.0f, 11.5f, 12.0f, 12.5f,
  13.0f, 13.1f, 13.2f, 13.3f, 13.4f, 13.5f, 13.6f, 13.7f, 13.8f, 13.9f,
  14.0f, 14.1f, 14.2f, 14.3f, 14.4f, 14.5f, 14.6f, 14.7f, 14.8f, 14.9f,
  15.0f, 15.1f, 15.2f, 15.3f, 15.4f, 15.5f, 15.6f, 15.7f, 15.8f, 15.9f,
  16.0f, 16.1f, 16.2f, 16.3f, 16.4f, 16.5f, 16.6f, 16.7f, 16.8f, 16.9f,
  17.0f, 18.0f, 20.0f, 24.0f };
static const float BW_T_EDGES_F[BW_T_KNOWN - 1]     = { 14.0f, 32.0f, 41.0f, 50.0f, 68.0f, 86.0f, 104.0f, 122.0f };
static const float BW_SOC_EDGES[BW_SOC_BINS - 2]    = { 10.0f, 20.0f, 30.0f, 40.0f, 50.0f, 60.0f, 70.0f, 80.0f, 90.0f, 95.0f };
static const float BW_RATE_EDGES_C[BW_RATE_BINS - 1] = { 0.02f, 0.05f, 0.1f, 0.2f, 0.5f, 1.0f };
static const float BW_CSOC_EDGES[BW_CSOC_BINS - 2]  = { 50.0f, 80.0f };
static const float BW_CYC_EDGES[BW_CYC_BINS - 1]    = { 5.0f, 10.0f, 20.0f, 30.0f, 40.0f, 50.0f, 60.0f, 70.0f, 80.0f, 90.0f };
static const float BW_FULL_EDGES_D[BW_FULL_BINS - 1] = { 1.0f, 2.0f, 4.0f, 7.0f, 14.0f, 30.0f, 60.0f };

static inline int bwBinOf(float x, const float *edges, int n) {   // n edges -> box 0..n
  int i = 0;
  while (i < n && x >= edges[i]) i++;
  return i;
}
static inline void bwAddDs(uint32_t &ds, uint8_t &carry, uint32_t dtMs) {
  const uint32_t t = (uint32_t)carry + dtMs;
  ds += t / 100UL;
  carry = (uint8_t)(t % 100UL);
}
static inline void bwAddCah(uint32_t &cah, uint32_t &res, uint64_t mAms) {   // 0.01 Ah = 36,000,000 mA ms
  const uint64_t t = (uint64_t)res + mAms;
  cah += (uint32_t)(t / 36000000ULL);
  res = (uint32_t)(t % 36000000ULL);
}
static inline uint32_t bwNowEpoch() { return clockIsReal() ? (uint32_t)time(nullptr) : 0; }

void batteryWearClear(BatteryWear &w) {
  memset(&w, 0, sizeof(w));
  w.vMaxTDf = BW_NO_TEMP_DF;
  w.tMaxDf = BW_NO_TEMP_DF;
  w.tMinChgDf = BW_NO_TEMP_DF;
  w.socMin = 255;
  w.lastSocBin = BW_SOC_BINS - 1;
  w.headMagic = BW_MAGIC;
  w.magic = BW_MAGIC;
}

static void bwCycCount(BatteryWear &w, uint16_t a, uint16_t b, uint32_t halves) {
  const uint16_t d = (a > b) ? a - b : b - a;
  const int cb = bwBinOf(d / 10.0f, BW_CYC_EDGES, BW_CYC_BINS - 1);
  w.cycHalf[cb] += halves;
  w.cycDepthSum[cb] += (uint32_t)d * halves;
  w.cycMidSum[cb] += (uint32_t)((a + b) / 2) * halves;
}

// Streaming rainflow (ASTM E1049 three-point): a range at least as large as the one before it closes that one, as a full cycle,
// or as a half cycle when it holds the start of history.
static void bwRfPush(BatteryWear &w, uint16_t p) {
  uint16_t *s = w.rfStack;
  if (w.rfN >= BW_RF_DEPTH) {   // residue full: retire the oldest leg as a half cycle
    bwCycCount(w, s[0], s[1], 1);
    memmove(&s[0], &s[1], (BW_RF_DEPTH - 1) * sizeof(uint16_t));
    w.rfN--;
  }
  s[w.rfN++] = p;
  while (w.rfN >= 3) {
    const int n = w.rfN;
    const uint16_t X = (s[n - 1] > s[n - 2]) ? s[n - 1] - s[n - 2] : s[n - 2] - s[n - 1];
    const uint16_t Y = (s[n - 2] > s[n - 3]) ? s[n - 2] - s[n - 3] : s[n - 3] - s[n - 2];
    if (X < Y) break;
    if (n == 3) { bwCycCount(w, s[0], s[1], 1); s[0] = s[1]; s[1] = s[2]; w.rfN = 2; }
    else { bwCycCount(w, s[n - 3], s[n - 2], 2); s[n - 3] = s[n - 1]; w.rfN -= 2; }
  }
}

static void bwRfTick(BatteryWear &w, float soc) {
  const uint16_t s = (uint16_t)constrain(lroundf(soc * 10.0f), 0L, 1000L);
  if (w.rfN == 0) { w.rfStack[0] = s; w.rfN = 1; w.rfExt = s; w.rfDir = 0; return; }
  if (w.rfDir == 0) {
    const uint16_t s0 = w.rfStack[w.rfN - 1];
    if (s >= s0 + BW_RF_HYST) { w.rfDir = 1; w.rfExt = s; }
    else if (s + BW_RF_HYST <= s0) { w.rfDir = -1; w.rfExt = s; }
  } else if (w.rfDir > 0) {
    if (s > w.rfExt) w.rfExt = s;
    else if (s + BW_RF_HYST <= w.rfExt) { bwRfPush(w, w.rfExt); w.rfDir = -1; w.rfExt = s; }
  } else {
    if (s < w.rfExt) w.rfExt = s;
    else if (s >= w.rfExt + BW_RF_HYST) { bwRfPush(w, w.rfExt); w.rfDir = 1; w.rfExt = s; }
  }
}

// Wall-clock interval, regulator-off time included: the battery sits partly charged whether or not anything is watching.
static void bwFullTick(BatteryWear &w, float soc, uint32_t nowE) {
  if (!nowE) return;
  if (soc >= 99.0f) {
    if (w.fullAway && w.fullLastEpoch && nowE > w.fullLastEpoch) {
      const uint32_t gap = nowE - w.fullLastEpoch;
      const int fb = bwBinOf(gap / 86400.0f, BW_FULL_EDGES_D, BW_FULL_BINS - 1);
      w.fullN[fb]++;
      w.fullSumS[fb] += gap;
    }
    w.fullAway = 0;
    w.fullLastEpoch = nowE;
  } else if (soc < 97.0f) {
    w.fullAway = 1;
  }
}

// Once per control tick in every mode: solar or shore power can stress the battery with the field off. mainVoltsOk is the
// tick's trust in its own battery reading (tier 3 reads the second sensor, tier 4 none).
void batteryWearTick(const TickSnapshot &tick, bool mainVoltsOk) {
  BatteryWear &w = batWear();
  static uint32_t lastMs = 0;
  // Observed time with no real clock, the part below one second (whole seconds go into lastAliveEpoch). One per record:
  // shared, a no-clock demo spell would be taken off the real record's next gap. A new demo copy starts its own from zero.
  static uint64_t unstampedReal = 0, unstampedDemo = 0;
  static const BatteryWear *lastRec = nullptr;
  if (&w != lastRec) {
    if (&w != &g_batWear) unstampedDemo = 0;
    lastRec = &w;
  }
  uint64_t &unstampedMs = (&w == &g_batWear) ? unstampedReal : unstampedDemo;
  uint32_t dt = (lastMs == 0) ? 0 : (tick.nowMs - lastMs);
  lastMs = tick.nowMs;
  if (dt > 1000) dt = 1000;   // a stall is not time at a condition

  // An external battery-voltage source reads at the battery itself, past a long ground wire.
  float v = NAN, ext;
  if (BatteryVoltageSource != 0 && chargeDecisionExternalV(ext)) v = ext;
  else if (mainVoltsOk) v = tick.currentBatteryVoltage;
  // Just after demo exit the probe still holds the simulated value until the 1-Wire task's first real read: unknown until then,
  // so a demo temperature never reaches the grids or the lifetime extremes.
  const float tF = (battTempActiveSrc == 1 && owRoleDemoStale(TR_BATT)) ? NAN : battTempActiveF;
  const float iA = (HAS_BATT_SHUNT && bcurFresh()) ? Bcur : netMonCurrentA();   // + = charging, NAN = none
  const float soc = socDecisionOk() ? socShownX100() / 100.0f : NAN;
  const uint32_t nowE = bwNowEpoch();
  // Producing, or its output unknown: the record never clears the alternator on a reading it cannot trust.
  const bool altUnknown = !altAmpsFresh() || IgnoreAltCurrent || LimpHome;
  const bool altMaybe = !gpio4IsLow && (altUnknown || MeasuredAmps > NoOutputAmps);

  const bool tKnown = isfinite(tF);
  const int tb = tKnown ? bwBinOf(tF, BW_T_EDGES_F, BW_T_KNOWN - 1) : BW_T_BINS - 1;
  const int16_t tDf = tKnown ? (int16_t)constrain(lroundf(tF * 10.0f), -32000L, 32000L) : BW_NO_TEMP_DF;
  const int sb = isfinite(soc) ? bwBinOf(soc, BW_SOC_EDGES, BW_SOC_BINS - 2) : BW_SOC_BINS - 1;

  // Time the record saw nothing: regulator off, a demo spell. Counted against the SoC last seen before it.
  if (nowE) {
    if (w.sinceEpoch == 0) w.sinceEpoch = nowE;
    if (w.lastAliveEpoch != 0 && nowE > w.lastAliveEpoch) {
      const uint32_t gap = nowE - w.lastAliveEpoch;
      if (gap > 5) {
        w.unobservedS += gap;
        w.unobsSocS[(w.lastSocBin < BW_SOC_BINS) ? w.lastSocBin : BW_SOC_BINS - 1] += gap;
        w.gapCount++;
      }
    }
    w.lastAliveEpoch = nowE;
    unstampedMs = 0;
  } else {
    // Observed with no real clock: not a gap. Its whole seconds move the stamp itself, which the record carries through
    // restarts and power-offs; counted in RAM, a session that never got the clock was later taken as time not recorded.
    unstampedMs += dt;
    if (w.lastAliveEpoch != 0) w.lastAliveEpoch += (uint32_t)(unstampedMs / 1000ULL);
    unstampedMs %= 1000ULL;
  }
  w.lastSocBin = (uint8_t)sb;

  bwAddDs(w.stDs[sb][tb], w.stRes, dt);
  if (tKnown) w.tSumDfMs[tb] += (int64_t)tDf * (int64_t)dt;

  if (isfinite(v) && v > 1.0f) {
    const float v12 = v * 12.0f / (float)SYSTEM_VOLTAGE_CLASS;
    const int vb = bwBinOf(v12, BW_V_EDGES_12V, BW_V_BINS - 1);
    const uint32_t mv12 = (uint32_t)lroundf(fminf(v12, 65.0f) * 1000.0f);
    bwAddDs(w.vtDs[vb][tb], w.vtRes, dt);
    w.vSumMvMs[vb] += (uint64_t)mv12 * dt;
    if (altMaybe) bwAddDs(w.vAltDs[vb], w.vAltRes, dt);
    if (isfinite(iA)) {
      bwAddDs(w.vIDs[vb], w.vIRes, dt);
      w.iSumMaMs[vb] += (int64_t)lroundf(constrain(iA, -5000.0f, 5000.0f) * 1000.0f) * (int64_t)dt;
    }
    if (mv12 > w.vMaxMv12) { w.vMaxMv12 = (uint16_t)mv12; w.vMaxTDf = tDf; w.vMaxEpoch = nowE; }
  } else {
    bwAddDs(w.noVoltDs, w.noVoltCarry, dt);
  }

  if (isfinite(iA)) {
    const float c = fabsf(iA) / (float)max(1, BatteryCapacity_Ah);
    const int rb = bwBinOf(c, BW_RATE_EDGES_C, BW_RATE_BINS - 1);
    const uint64_t mAms = (uint64_t)lroundf(fminf(fabsf(iA), 5000.0f) * 1000.0f) * dt;
    if (iA >= 0.0f) {
      const int cb = isfinite(soc) ? bwBinOf(soc, BW_CSOC_EDGES, BW_CSOC_BINS - 2) : BW_CSOC_BINS - 1;
      bwAddCah(w.chgCah[tb][rb][cb], w.chgRes, mAms);
      // Other sources are not measured, so the alternator is credited first, up to its whole output.
      if (altMaybe) {
        const float share = (altUnknown || iA <= 0.0f) ? 1.0f : fminf(1.0f, MeasuredAmps / iA);
        bwAddCah(w.chgAltCah[tb][rb][cb], w.chgAltRes, (uint64_t)((double)mAms * share));
      }
      if (tKnown && c > BW_RATE_EDGES_C[0] && (w.tMinChgDf == BW_NO_TEMP_DF || tDf < w.tMinChgDf)) {
        w.tMinChgDf = tDf; w.tMinChgEpoch = nowE;
      }
    } else {
      bwAddCah(w.disCah[tb][rb], w.disRes, mAms);
    }
  }

  if (tKnown && (w.tMaxDf == BW_NO_TEMP_DF || tDf > w.tMaxDf)) { w.tMaxDf = tDf; w.tMaxEpoch = nowE; }
  if (isfinite(soc)) {
    const uint8_t s = (uint8_t)constrain(lroundf(soc), 0L, 100L);
    if (w.socMin == 255 || s < w.socMin) { w.socMin = s; w.socMinEpoch = nowE; }
    bwRfTick(w, soc);
    bwFullTick(w, soc, nowE);
  }
}

// One JSON shape for /getBatteryWear and the cloud's battery_wear: sparse (non-empty boxes only), seconds and Ah as
// decimals, box edges included. Returns the length, or 0 if cap was too small.
size_t batteryWearJson(char *buf, size_t cap, const BatteryWear &w) {
  size_t n = 0;
  bool over = false;
  auto put = [&](const char *fmt, ...) {
    if (over) return;
    va_list ap;
    va_start(ap, fmt);
    int r = vsnprintf(buf + n, cap - n, fmt, ap);
    va_end(ap);
    if (r < 0 || (size_t)r >= cap - n) { over = true; return; }
    n += (size_t)r;
  };
  auto edges = [&](const char *name, const float *e, int cnt, const char *fmt) {
    put("\"%s\":[", name);
    for (int i = 0; i < cnt; i++) { put(i ? "," : ""); put(fmt, (double)e[i]); }
    put("]");
  };
  auto opt = [&](bool ok, const char *fmt, double val) { if (ok) put(fmt, val); else put("null"); };

  put("{\"v\":3,\"k\":%.2f,\"cap_ah\":%d,\"since\":%lu,\"unobs_s\":%lu,\"gaps\":%lu,\"no_v_s\":%lu.%lu,\"edges\":{",
      (double)SYSTEM_VOLTAGE_CLASS / 12.0, (int)BatteryCapacity_Ah, (unsigned long)w.sinceEpoch,
      (unsigned long)w.unobservedS, (unsigned long)w.gapCount,
      (unsigned long)(w.noVoltDs / 10UL), (unsigned long)(w.noVoltDs % 10UL));
  edges("v12", BW_V_EDGES_12V, BW_V_BINS - 1, "%.1f");  put(",");
  edges("t_f", BW_T_EDGES_F, BW_T_KNOWN - 1, "%.0f");   put(",");
  edges("soc", BW_SOC_EDGES, BW_SOC_BINS - 2, "%.0f");  put(",");
  edges("rate_c", BW_RATE_EDGES_C, BW_RATE_BINS - 1, "%.2f"); put(",");
  edges("csoc", BW_CSOC_EDGES, BW_CSOC_BINS - 2, "%.0f"); put(",");
  edges("cyc", BW_CYC_EDGES, BW_CYC_BINS - 1, "%.0f");   put(",");
  edges("full_d", BW_FULL_EDGES_D, BW_FULL_BINS - 1, "%.0f");
  put("},\"vt\":[");
  bool first = true;
  for (int vb = 0; vb < BW_V_BINS; vb++)
    for (int tb = 0; tb < BW_T_BINS; tb++) {
      const uint32_t ds = w.vtDs[vb][tb];
      if (!ds) continue;
      put("%s[%d,%d,%lu.%lu]", first ? "" : ",", vb, tb, (unsigned long)(ds / 10UL), (unsigned long)(ds % 10UL));
      first = false;
    }
  put("],\"vb\":[");
  first = true;
  for (int vb = 0; vb < BW_V_BINS; vb++) {
    uint32_t ds = 0;
    for (int tb = 0; tb < BW_T_BINS; tb++) ds += w.vtDs[vb][tb];
    if (!ds) continue;
    put("%s[%d,%.3f,%lu.%lu,%lu.%lu,%lu.%lu,", first ? "" : ",", vb,
        (double)w.vSumMvMs[vb] / ((double)ds * 100.0) / 1000.0,
        (unsigned long)(ds / 10UL), (unsigned long)(ds % 10UL),
        (unsigned long)(w.vAltDs[vb] / 10UL), (unsigned long)(w.vAltDs[vb] % 10UL),
        (unsigned long)(w.vIDs[vb] / 10UL), (unsigned long)(w.vIDs[vb] % 10UL));
    opt(w.vIDs[vb] > 0, "%.2f", w.vIDs[vb] ? (double)w.iSumMaMs[vb] / ((double)w.vIDs[vb] * 100.0) / 1000.0 : 0.0);
    put("]");
    first = false;
  }
  put("],\"t_avg\":[");
  for (int tb = 0; tb < BW_T_KNOWN; tb++) {
    uint32_t ds = 0;
    for (int sb = 0; sb < BW_SOC_BINS; sb++) ds += w.stDs[sb][tb];
    put(tb ? "," : "");
    opt(ds > 0, "%.1f", ds ? (double)w.tSumDfMs[tb] / ((double)ds * 100.0) / 10.0 : 0.0);
  }
  put("],\"st\":[");
  first = true;
  for (int sb = 0; sb < BW_SOC_BINS; sb++)
    for (int tb = 0; tb < BW_T_BINS; tb++) {
      const uint32_t ds = w.stDs[sb][tb];
      if (!ds) continue;
      put("%s[%d,%d,%lu.%lu]", first ? "" : ",", sb, tb, (unsigned long)(ds / 10UL), (unsigned long)(ds % 10UL));
      first = false;
    }
  put("],\"chg\":[");
  first = true;
  for (int tb = 0; tb < BW_T_BINS; tb++)
    for (int rb = 0; rb < BW_RATE_BINS; rb++)
      for (int cb = 0; cb < BW_CSOC_BINS; cb++) {
        const uint32_t c = w.chgCah[tb][rb][cb], a = w.chgAltCah[tb][rb][cb];
        if (!c && !a) continue;
        put("%s[%d,%d,%d,%lu.%02lu,%lu.%02lu]", first ? "" : ",", tb, rb, cb, (unsigned long)(c / 100UL), (unsigned long)(c % 100UL),
            (unsigned long)(a / 100UL), (unsigned long)(a % 100UL));
        first = false;
      }
  put("],\"dis\":[");
  first = true;
  for (int tb = 0; tb < BW_T_BINS; tb++)
    for (int rb = 0; rb < BW_RATE_BINS; rb++) {
      const uint32_t c = w.disCah[tb][rb];
      if (!c) continue;
      put("%s[%d,%d,%lu.%02lu]", first ? "" : ",", tb, rb, (unsigned long)(c / 100UL), (unsigned long)(c % 100UL));
      first = false;
    }
  put("],\"unobs_soc\":[");
  for (int sb = 0; sb < BW_SOC_BINS; sb++) put("%s%lu", sb ? "," : "", (unsigned long)w.unobsSocS[sb]);
  put("],\"cyc\":[");
  first = true;
  for (int cb = 0; cb < BW_CYC_BINS; cb++) {
    const uint32_t h = w.cycHalf[cb];
    if (!h) continue;
    put("%s[%d,%lu,%.1f,%.1f]", first ? "" : ",", cb, (unsigned long)h,
        w.cycDepthSum[cb] / (10.0 * h), w.cycMidSum[cb] / (10.0 * h));
    first = false;
  }
  put("],\"cyc_open\":[");
  for (int i = 0; i < w.rfN && i < BW_RF_DEPTH; i++) put("%s%.1f", i ? "," : "", w.rfStack[i] / 10.0);
  if (w.rfN && w.rfDir) put(",%.1f", w.rfExt / 10.0);
  put("],\"full\":[");
  first = true;
  for (int fb = 0; fb < BW_FULL_BINS; fb++) {
    const uint32_t c = w.fullN[fb];
    if (!c) continue;
    put("%s[%d,%lu,%.2f]", first ? "" : ",", fb, (unsigned long)c, w.fullSumS[fb] / (86400.0 * c));
    first = false;
  }
  const uint32_t nowE = bwNowEpoch();
  put("],\"full_last\":%lu,\"since_full_s\":", (unsigned long)w.fullLastEpoch);
  if (!w.fullLastEpoch || !nowE) put("null");
  else put("%lu", (unsigned long)((w.fullAway && nowE > w.fullLastEpoch) ? nowE - w.fullLastEpoch : 0));
  put(",\"ext\":{\"vmax\":");
  opt(w.vMaxMv12 > 0, "%.3f", w.vMaxMv12 / 1000.0);
  put(",\"vmax_at\":%lu,\"vmax_tf\":", (unsigned long)w.vMaxEpoch);
  opt(w.vMaxTDf != BW_NO_TEMP_DF, "%.1f", w.vMaxTDf / 10.0);
  put(",\"tmax_f\":");
  opt(w.tMaxDf != BW_NO_TEMP_DF, "%.1f", w.tMaxDf / 10.0);
  put(",\"tmax_at\":%lu,\"tmin_chg_f\":", (unsigned long)w.tMaxEpoch);
  opt(w.tMinChgDf != BW_NO_TEMP_DF, "%.1f", w.tMinChgDf / 10.0);
  put(",\"tmin_chg_at\":%lu,\"soc_min\":", (unsigned long)w.tMinChgEpoch);
  opt(w.socMin != 255, "%.0f", (double)w.socMin);
  put(",\"soc_min_at\":%lu}}", (unsigned long)w.socMinEpoch);
  return over ? 0 : n;
}

// NVS checksums a blob from the source, then reads the source again to write it, and the loop changes the live record every
// tick: write from a private copy (firmware-internals.md, "NVS blobs are written from a copy").
// Field cut only: saveNVSDataFull() also runs from owner reset buttons and demo entry, which can come with the field on.
// Skipping costs nothing: the RTC copy keeps the record until the next field-cut save.
bool batteryWearSaveTo(nvs_handle_t h) {
  if (!gpio4IsLow) return false;
  g_batWearLastSaveMs = millis();   // also on a failure: one try per hour, never every pass
  const bool ownerReset = g_batWearSaveReq;
  g_batWearSaveReq = false;
  if (g_batWearStoredForeign && !ownerReset) return false;   // only an owner's reset replaces a record this image cannot read
  BatteryWear *copy = (BatteryWear *)ps_malloc(sizeof(BatteryWear));
  if (!copy) return false;
  memcpy(copy, &g_batWear, sizeof(BatteryWear));
  const bool ok = nvsNote(nvs_set_blob(h, "BattWear", copy, sizeof(BatteryWear))) == ESP_OK;
  free(copy);
  if (ok) g_batWearStoredForeign = false;
  return ok;
}

// Records import: rec (a validated BatteryWear) becomes the NVS copy, or nullptr erases it. The live RTC copy is
// invalidated so the import reboot loads the NVS one; importRebootPending keeps every saver off it until then.
bool batteryWearImport(const uint8_t *rec, size_t n) {
  nvs_handle_t h;
  if (nvs_open("storage", NVS_READWRITE, &h) != ESP_OK) return false;
  bool ok;
  if (rec) ok = nvs_set_blob(h, "BattWear", rec, n) == ESP_OK;
  else { const esp_err_t e = nvs_erase_key(h, "BattWear"); ok = (e == ESP_OK || e == ESP_ERR_NVS_NOT_FOUND); }
  if (ok) ok = nvs_commit(h) == ESP_OK;
  nvs_close(h);
  if (ok) { g_batWear.magic = 0; g_batWear.headMagic = 0; }
  return ok;
}

// Boot only: a demo-exit reload must not roll the live record back to the last save.
void batteryWearLoadFrom(nvs_handle_t h) {
  static bool done = false;
  if (done) return;
  done = true;
  size_t sz = 0;
  const bool stored = nvs_get_blob(h, "BattWear", nullptr, &sz) == ESP_OK;
  // The factory image is never updated, so a stored record of another size came from a newer release: batteryWearSaveTo
  // keeps off it. On any other image that record is an older layout, and the first save replaces it.
  g_batWearStoredForeign = stored && sz != sizeof(BatteryWear) && otaRunningFactory();
  if (g_batWearRtcValid) return;
  if (!stored || sz != sizeof(BatteryWear)) return;   // none, or another layout
  BatteryWear *tmp = (BatteryWear *)ps_malloc(sizeof(BatteryWear));
  if (!tmp) return;
  if (nvs_get_blob(h, "BattWear", tmp, &sz) == ESP_OK && tmp->magic == BW_MAGIC && tmp->headMagic == BW_MAGIC) memcpy(&g_batWear, tmp, sizeof(BatteryWear));
  free(tmp);
}

// Field cut only (a flash write stalls the cache): the loop's hourly save and a reset's rewrite.
void batteryWearSaveNow() {
  if (hardwarePresent != 1 || demoSeal || importRebootPending) return;
  nvs_handle_t h;
  if (nvsNote(nvs_open("storage", NVS_READWRITE, &h)) != ESP_OK) { g_batWearLastSaveMs = millis(); return; }
  batteryWearSaveTo(h);
  nvsNote(nvs_commit(h));
  nvs_close(h);
}

// BATTERY_TYPE is free text from Vessel Info, so substring-match the common lithium spellings.
bool batteryIsLithium() {
  String bt = BATTERY_TYPE;
  bt.toLowerCase();
  return bt.indexOf("lifepo") >= 0 || bt.indexOf("lithium") >= 0 ||
         bt.indexOf("li-ion") >= 0 || bt.indexOf("liion") >= 0 || bt.indexOf("lfp") >= 0;
}

void updateINA228OvervoltageThreshold() {
  if (INADisconnected != 0) {
    queueConsoleMessageF("INA228: Cannot update threshold - chip not connected");
    return;
  }

  // Programs the ALERT comparator from VoltageHardwareLimit (persisted user setting, top OV rung, no derivation).
  // Guidance: 0.2 V x class/12 below the BMS charge-disconnect, one rung ABOVE the software instant cut, so the pin is
  // purely the MCU-hang backstop. SLOWALERT compares the averaged value (~4.5 ms field-on). Never the timed layer: AVG
  // applies to ALL inputs, so a slower bus average would slow CURRENT updates and kill 5 ms load-dump/CV sampling (TI SLYS021).

  const double LSB = 0.003125;                                           // 3.125 mV/LSB
  uint16_t thresholdLSB = (uint16_t)(VoltageHardwareLimit / LSB + 0.5);  // Round instead of truncate

  if (!g_inaQuietConfig) {
    queueConsoleMessageF("INA228 threshold calc: %.3fV / %.6f = %u LSB", VoltageHardwareLimit, LSB, (unsigned)thresholdLSB);
    queueConsoleMessageF("INA228 effective threshold: %.3fV", (double)thresholdLSB * LSB);
  }

  INA.setBusOvervoltageTH(thresholdLSB);
  INA.setBusUndervoltageTH(0x0000);  // under-voltage threshold deliberately disabled

  INA.setDiagnoseAlertBit(INA228_DIAG_SLOW_ALERT);        // SLOW_ALERT: compare uses the averaged value
  INA.clearDiagnoseAlertBit(INA228_DIAG_ALERT_LATCH);     // Transparent mode - alerts clear when condition clears
  INA.clearDiagnoseAlertBit(INA228_DIAG_ALERT_POLARITY);  // Active-low open-drain (default)
  INA.setDiagnoseAlertBit(INA228_DIAG_BUS_OVER_LIMIT);    // Enable BUSOL reporting

  uint16_t readback_BOVL = INA.getBusOvervoltageTH();
  uint16_t readback_BUVL = INA.getBusUndervoltageTH();

  if (!g_inaQuietConfig) queueConsoleMessageF("INA228 readback: BOVL=0x%04X (%.3fV), BUVL=0x%04X",
                       (unsigned)readback_BOVL, (double)readback_BOVL * LSB, (unsigned)readback_BUVL);

  if (readback_BOVL != thresholdLSB) {
    queueConsoleMessageF("WARNING: BOVL write failed - expected 0x%04X, got 0x%04X",
                         (unsigned)thresholdLSB, (unsigned)readback_BOVL);
  }
  if (readback_BUVL != 0) {
    queueConsoleMessageF("WARNING: BUVL not cleared - still 0x%04X", (unsigned)readback_BUVL);
  }

  if (!g_inaQuietConfig) queueConsoleMessageF(
    "INA228: Overvoltage threshold=%.2fV | SLOW_ALERT ON (averaged compare; ~4.5ms in fast charging mode)",
    VoltageHardwareLimit);
}

void checkWebFilesExist() {
  const char *gzFiles[] = {
    "/index.html.gz",
    "/styles.css.gz",
    "/script.js.gz",
    "/uPlot.min.css.gz",
    "/uPlot.iife.min.js.gz"
  };

  int missingCount = 0;
  Serial.println("=== CHECKING WEB FILES ===");

  if (!ensureWebFS()) {
    Serial.println("ERROR: Web filesystem not mounted!");
    queueConsoleMessage("CRITICAL: Web filesystem mount failed!");
    return;
  }

  for (size_t i = 0; i < sizeof(gzFiles) / sizeof(gzFiles[0]); i++) {
    if (!webFS.exists(gzFiles[i])) {
      Serial.printf("MISSING: %s\n", gzFiles[i]);
      missingCount++;
    } else {
      Serial.printf("Found: %s\n", gzFiles[i]);
    }
  }

  if (missingCount > 0) {
    Serial.println("===============================================");
    Serial.println("ERROR: Missing web interface files!");
    Serial.printf("Missing %d critical files from web partition\n", missingCount);
    Serial.println("Web files should be in factory_fs or prod_fs partition");
    Serial.println("Currently using: " + String(usingFactoryWebFiles ? "factory_fs" : "prod_fs"));
    Serial.println("===============================================");

    queueConsoleMessage("CRITICAL: " + String(missingCount) + " web files missing from web partition!");

  } else {
    Serial.println("All critical web files found");
    Serial.println("Using web files from: " + String(usingFactoryWebFiles ? "factory_fs" : "prod_fs"));
    queueConsoleMessage("Web interface files verified OK");
  }
}

// Inter-sample gap meter for a slow ADS channel (ch 0 battV, ch 2 RPM), on each VALID reading. "worst" resets
// on Reset Peak Values; shown at Live Data → ESP32.
static inline void adsGapUpdate(uint8_t ch, uint32_t now) {
  uint32_t *prev  = (ch == 0) ? &ch0GapPrevMs  : &ch2GapPrevMs;
  uint16_t *last  = (ch == 0) ? &ch0GapLastMs  : &ch2GapLastMs;
  uint16_t *worst = (ch == 0) ? &ch0GapWorstMs : &ch2GapWorstMs;
  uint32_t g = (*prev == 0) ? 0 : (now - *prev);
  if (g > 65535u) g = 65535u;                  // clamp (a >65s gap means the channel is dead)
  *last = (uint16_t)g;
  if ((uint16_t)g > *worst) *worst = (uint16_t)g;
  if (!gpio4IsLow) {  // field-on split — excludes field-off background passes that stretch gaps harmlessly
    uint16_t *fw = (ch == 0) ? &ch0GapFieldOnWorstMs : &ch2GapFieldOnWorstMs;
    if ((uint16_t)g > *fw) *fw = (uint16_t)g;
  }
  *prev = now;
}


void ReadAnalogInputs() {
  // ft_rai_total = true worst case incl. I2C timeouts; the section timers locate which sub-block spiked.
  TIMED_CALL(ft_rai_total, _ReadAnalogInputs_inner());
}

// ADS1115 per-channel consecutive invalid reads (I2C failure or a value outside the channel's window),
// indexed by mux channel; reset by a commit. The §10.2/§10.3 stale rules read them.
static uint8_t adsMissRun[4] = { 0, 0, 0, 0 };
static uint32_t adsLastStepMs = 0;   // last ADS_READ_RESULT step — the wall-clock backstops count only while this is recent

uint16_t inaExpectedBovlLsb() {
  return (uint16_t)(VoltageHardwareLimit / 0.003125 + 0.5);   // 3.125 mV/LSB, same rounding as updateINA228OvervoltageThreshold
}

// Load-dump tier counters: one step per INA228 read, so "consecutive" means adjacent readings. Duty is
// written only by the control tick (governor_apply), which consumes g_ldTripLatch/g_ldTripNow. fresh =
// this read produced a new g_dBcur_dt; a dropped read neither extends nor breaks a run.
static uint8_t ldC1 = 0, ldC2 = 0, ldC3 = 0;

// Also called by the control tick in its gate-closed branch and on the pass after one that left the gate
// closed, so a close-and-reopen between two INA228 reads cannot carry counts or a trip across it.
void loadDumpReset() {
  ldC1 = ldC2 = ldC3 = 0;
  g_ldTripNow = false;
  g_ldTripLatch = false;
}

static void loadDumpStep(bool fresh, float dIdt) {
  if (!g_ldArmed || !LoadDumpEnable || !inaFastModeActive || !HAS_BATT_SHUNT) {
    loadDumpReset();
    return;
  }
  if (!fresh) return;
  ldC1 = (dIdt > LoadDumpDtThresh1) ? (uint8_t)(ldC1 < 255 ? ldC1 + 1 : 255) : 0;
  ldC2 = (dIdt > LoadDumpDtThresh)  ? (uint8_t)(ldC2 < 255 ? ldC2 + 1 : 255) : 0;
  ldC3 = (dIdt > LoadDumpDtThresh3) ? (uint8_t)(ldC3 < 255 ? ldC3 + 1 : 255) : 0;
  g_ldTripNow = (ldC1 >= LoadDumpN1) || (ldC2 >= LoadDumpN2) || (ldC3 >= LoadDumpN3);
  if (g_ldTripNow) {
    g_ldTripDbdt = g_ldTripLatch ? fmaxf(g_ldTripDbdt, dIdt) : dIdt;
    g_ldTripLatch = true;
  }
}

void _ReadAnalogInputs_inner() {

  // ── INA228 Battery Monitor ────────────────────────────────────────────────
  static unsigned long lastINARead_local = 0;

  // Speed mode switch — fast (~4.5ms) when field gate is open, slow (~1061ms) when off.
  // One verified ADC_CONFIG write, only on transition; no cost on steady state.
  if (INADisconnected == 0) {
    bool fieldGateOpen = !gpio4IsLow;
    if (fieldGateOpen && !inaFastModeActive) {
      if (inaWriteAdcConfig(INA_ADC_CFG_FAST)) {   // ≈ 4.5ms, inside the 5ms poll; re-asserts VTCT after an INA228 brownout
        IBV_filtered = IBV;                 // reseed EMA so CV loop starts clean
        inaReadInterval = INA_FAST_INTERVAL_MS;
        inaFastModeActive = true;
      }
    } else if (!fieldGateOpen && inaFastModeActive) {
      if (inaWriteAdcConfig(INA_ADC_CFG_SLOW)) {   // 128 samples x 8290µs ≈ 1061ms, inside the 1100ms poll
        inaReadInterval = INA_SLOW_INTERVAL_MS;
        inaFastModeActive = false;
      }
    }
  }

  // Consecutive invalid INA228 reads (I2C error, NaN, out of window), saturating at 255. §10.1 counts reads, not
  // wall-clock: reads happen only from loop(), so a long loop pass must not read as a dead chip.
  static uint8_t inaMissRun = 0;
  static bool inaMissRunFieldOn = false;   // the current miss run began with the field on: it keeps the field-on threshold even after a cut
  static bool inaLastMissI2c = false;      // the latest miss was an I2C error (NACK) rather than a read outside the window
  // A chip that reads as disconnected is still polled at the slow cadence so it can come back; its
  // first valid read re-arms it (inaApplyConfig) — a power-cycled chip has lost its ALERT threshold.
  if (millis() - lastINARead_local >= inaReadInterval
      && (INADisconnected == 0 || millis() - lastINARead_local >= INA_SLOW_INTERVAL_MS)) {
    {
      lastINARead_local = millis();
      // Interval stats only in fast mode (inaFastModeActive, not fieldActiveStatus, so a slow ~1061 ms read is
      // never a false outlier at gate transitions); windows reset on each fast-mode rising edge.
      static bool lastFastMode = false;
      bool nowFastMode = inaFastModeActive;
      if (nowFastMode && !lastFastMode) resetINA228IntervalWindows();
      lastFastMode = nowFastMode;
      if (nowFastMode) recordINA228Interval(lastINARead_local);

      // ft_rai_ina228 / AnalogReadTime aliases: worstWindow + lastCall updated by macro
      TIMED_CALL(ft_rai_ina228, ([&]() {
                   bool busOk = false;
                   bool ldFresh = false;   // this read produced a new g_dBcur_dt (loadDumpStep)
                   try {
                     uint32_t inaBusT0 = micros();
                     // Read into locals; the globals are committed only when the read is valid (§10.1).
                     // The library returns 0 on an I2C error and flags it in getLastError().
                     float busV = INA.getBusVoltage();
                     int busErr = INA.getLastError();
                     float shuntMv = INA.getShuntVoltage() * 1000;
                     int shuntErr = INA.getLastError();
                     uint32_t inaBusDt = micros() - inaBusT0;            // time in JUST the two Wire reads
                     if (inaBusDt > inaBusReadWorstUs) inaBusReadWorstUs = inaBusDt;
                     if (inaBusDt > 15000UL) inaBusSlowCount++;          // ≥1 Wire-timeout's worth = bus stall
                     bool shuntOk = (shuntErr == 0) && !isnan(shuntMv);

                     // Regulator Ground Wire on the LOAD side of a battery-negative shunt: board ground sits I*Rshunt
                     // below the post, so IBV reads HIGH while charging. The INA228's differential reading IS that drop,
                     // so it is subtracted. Raw shunt volts only: BatteryCOffset must not leak in.
                     if (ShuntLead == 1 && HAS_BATT_SHUNT && shuntOk) {
                       busV -= (InvertBattAmps ? -1.0f : 1.0f) * shuntMv / 1000.0f;
                     }

                     busOk = (busErr == 0) && !isnan(busV) && busV > 5.0 && busV < fminf(85.0f, 70.0f * ((float)SYSTEM_VOLTAGE_CLASS / 12.0f));  // garbage-reject ceiling scales with class, capped at INA228 85V full scale
                     if (!busOk) inaLastMissI2c = (busErr != 0);
                     // Sticky for the whole miss run: a chip reset whose LAST dropped read answers (power-on 0, out of
                     // window) or falls between polls leaves BOVL at its power-on maximum = hardware OV off.
                     // inaLastMissI2c keeps its "latest miss" meaning for the disconnected line below.
                     static bool inaMissRunHadI2c = false;
                     if (!busOk && busErr != 0) inaMissRunHadI2c = true;
                     // The chip ANSWERED (in range or not): it is connected again, whatever it is reading.
                     if (busErr == 0 && INADisconnected != 0) {
                       INADisconnected = 0;
                       INA.begin();
                       inaApplyConfig();
                       queueConsoleMessage("INA228 responding again — chip re-initialized, hardware overvoltage protection re-armed");
                     }
                     if (busOk) {
                       IBV = busV;
                       MARK_FRESH(IDX_IBV);
                       aggIbv.add(IBV);   // every valid INA228 sample feeds the CSV1 window aggregation
                       if (inaMissRun > 0 && inaMissRunHadI2c) {
                         // A reset shorter than the 3 s disconnect line resumes at power-on defaults (BOVL at
                         // maximum = hardware OV off), so every miss run that saw an I2C miss re-arms the chip (§1.4).
                         g_inaQuietConfig = true;
                         inaApplyConfig();
                         g_inaQuietConfig = false;
                         queueConsoleMessageF("INA228 back after %u dropped reads — configuration and hardware overvoltage threshold re-applied", (unsigned)inaMissRun);
                       }
                       inaMissRunHadI2c = false;
                       // A shunt NACK with a good bus read must not commit a current made of BatteryCOffset alone.
                       if (shuntOk) {
                         ShuntVoltage_mV = shuntMv;
                         Bcur = (ShuntResistanceMicroOhm > 0) ? (ShuntVoltage_mV * 1000.0f / ShuntResistanceMicroOhm) : 0.0f;
                         Bcur = Bcur + BatteryCOffset;
                         if (InvertBattAmps == 1) {
                           Bcur = -Bcur;
                         }
                         BatteryCurrent_scaled = Bcur * 100;
                         MARK_FRESH(IDX_BCUR);
                         aggBcur.add(Bcur);
                       } else {
                         ina228ErrorCount++;
                       }
                       frtInaSample(Bcur, IBV, shuntOk);

                       // IBV EMA — used by getFiltV() and CV loop error terms
                       // dBcur/dt — positive value = load dump (loads disconnected, OV risk)
                       {
                         uint32_t nowIna = millis();
                         static bool ibv_ema_init = false;
                         static uint32_t lastIbvEmaMs = 0;
                         if (!ibv_ema_init) {
                           IBV_filtered = IBV;
                           g_cvKdFiltV = IBV;
                           ibv_ema_init = true;
                         } else {
                           float dt_f = fmaxf(1.0f, (float)(nowIna - lastIbvEmaMs));
                           float alpha = dt_f / (VoltageFilterTC + dt_f);
                           IBV_filtered = alpha * IBV + (1.0f - alpha) * IBV_filtered;
                           // Dedicated D-term voltage EMA — separate TC so tuning the D term's noise floor
                           // never shifts the shared IBV_filtered (stage machine). CvKdVoltFiltTC=0 -> raw IBV.
                           float alphaKd = dt_f / (fmaxf(CvKdVoltFiltTC, 1.0f) + dt_f);
                           g_cvKdFiltV = alphaKd * IBV + (1.0f - alphaKd) * g_cvKdFiltV;
                         }
                         lastIbvEmaMs = nowIna;
                         ibvFreshFlag = true;

                         // No shunt: the derivative is input noise, so g_dBcur_dt stays 0 and the slew roll stays
                         // empty (no fake measurement in CSV2 or the load-dump gate-tuning readout).
                         static float bcurPrev = 0.0f;
                         static uint32_t bcurPrevMs = 0;
                         if (HAS_BATT_SHUNT && shuntOk) {
                           if (bcurPrevMs > 0) {
                             uint32_t dtBcur = nowIna - bcurPrevMs;
                             if (dtBcur >= 3 && dtBcur < 2000) {
                               g_dBcur_dt = (Bcur - bcurPrev) / ((float)dtBcur * 0.001f);
                               ldFresh = true;
                               rollUpdate(ROLL_LDSLEW, g_dBcur_dt);   // load-dump slew gate-tuning readout
                             }
                           }
                           bcurPrev = Bcur;
                           bcurPrevMs = nowIna;
                         } else if (!HAS_BATT_SHUNT) {
                           g_dBcur_dt = 0.0f;
                         }
                       }

                       // Fast Bcur (+ co-sampled MeasuredAmps) into the filtered-ripple capture (§3.1), always on: peak
                       // IExcessTau-filtered pk-pk per FaCell; the 3-level test ring appends only when armed.
                       if (shuntOk && altAmpsFresh()) faFiltRippleUpdate(Bcur, MeasuredAmps, RPM);

                       if (!IgnoreBattVMain && !LimpHome) {   // statistics only: an owner-ignored reading is not data
                         if (IBV > IBVMax)              { IBVMax              = IBV; }
                         if (IBV > PeakVoltage_AllTime) { PeakVoltage_AllTime = IBV; }
                         if (IBV < MinVoltage)          { MinVoltage          = IBV; }
                         if (IBV < MinVoltage_AllTime)  { MinVoltage_AllTime  = IBV; }
                         wmIgnUpdate(wmIgn_IBV,  IBV);   // ignition-cycle watermarks (lo + hi)
                       }
                       // No shunt: the battery-current watermark stays NAN, not an unconnected input's excursions.
                       if (HAS_BATT_SHUNT && shuntOk) wmIgnUpdate(wmIgn_Bcur, Bcur);
                     } else {
                       ina228ErrorCount++;   // I2C error or implausible read — dropped (no MARK_FRESH), IBV holds
                     }

                   } catch (...) {
                     ina228ErrorCount++;   // exception path — visible on dashboard "I2C Bus Health"
                     // no MARK_FRESH; one rare Serial line kept for USB debug
                     static unsigned long lastINAFailureWarning = 0;
                     if (millis() - lastINAFailureWarning > 10000) {
                       Serial.println("INA228 read failed");
                       lastINAFailureWarning = millis();
                     }
                   }
                   loadDumpStep(ldFresh, g_dBcur_dt);
                   if (busOk) inaMissRun = 0;
                   else {
                     if (inaMissRun == 0) inaMissRunFieldOn = !gpio4IsLow;
                     if (inaMissRun < 255) inaMissRun++;
                   }
                 }()));
    }
  }

  // §10.1 / §1.4: main battery voltage stale (read-count rule + wall-clock backstop) -> REASON_VOLTAGE_STALE, mask bit 3.
  // 3 s of I2C misses also sets INADisconnected (mask bit 8) until the next answered read. An answering read outside
  // the window (bench, no battery) is stale, not a dead chip.
  {
    uint32_t nowMs = millis();
    static bool prevFieldOn = false;
    static uint32_t fieldOnMs = 0;
    bool fieldOn = !gpio4IsLow;
    if (fieldOn && !prevFieldOn) fieldOnMs = nowMs;
    prevFieldOn = fieldOn;
    uint32_t ibvAge = (dataTimestamps[IDX_IBV] == 0) ? nowMs : (nowMs - dataTimestamps[IDX_IBV]);
    // The field-on backstop counts from the later of the last valid read and the field-on edge, so a
    // slow-mode read age carried into the first field-on tick cannot trip it.
    uint32_t sinceValid = (fieldOn && (nowMs - fieldOnMs) < ibvAge) ? (nowMs - fieldOnMs) : ibvAge;
    bool fieldOnRule = fieldOn || (inaMissRun > 0 && inaMissRunFieldOn);
    g_ibvStale = (inaMissRun >= (fieldOnRule ? 10 : 3)) || (sinceValid > (fieldOnRule ? 1000UL : 5000UL));
    static uint32_t lastOutOfRangeMsgMs = 0;
    if (ibvAge > 3000UL && INADisconnected == 0) {
      if (inaLastMissI2c) {
        INADisconnected = 1;
        queueConsoleMessageF("INA228 not responding: no valid bus-voltage read for %.1f s (%lu dropped reads) — main battery voltage lost",
                             ibvAge / 1000.0f, (unsigned long)ina228ErrorCount);
      } else if ((uint32_t)(nowMs - lastOutOfRangeMsgMs) >= 30000UL) {
        lastOutOfRangeMsgMs = nowMs;
        queueConsoleMessageF("INA228 reading out of range for %.1f s — main battery voltage not updated (chip is answering)", ibvAge / 1000.0f);
      }
    }
  }

  // ── INA228 die temperature ───────────────────────────────────────────────
  // Own 1 Hz timer, deliberately NOT in the 5ms IBV path: the die moves over seconds, so reading it
  // there would spend 24ms/s of bus time to learn nothing extra. Cost lands inside ft_rai_total.
  if (INADisconnected == 0) {
    static unsigned long lastInaTempMs = 0;
    static uint8_t inaDieWarmup = 0;     // valid samples discarded since boot
    static float   inaDiePrevF  = NAN;   // previous sample — the corroborating witness for the max
    // §1.4: read the hardware OV threshold back every 30 s; a chip that lost it (reset between polls) is re-armed.
    static unsigned long lastBovlCheckMs = 0;
    if (millis() - lastBovlCheckMs >= 30000UL) {
      lastBovlCheckMs = millis();
      uint16_t bovl = INA.getBusOvervoltageTH();
      if (INA.getLastError() == 0 && bovl != inaExpectedBovlLsb()) {
        queueConsoleMessageF("INA228 hardware overvoltage threshold read back as 0x%04X, expected 0x%04X — re-applying", (unsigned)bovl, (unsigned)inaExpectedBovlLsb());
        g_inaQuietConfig = true;
        inaApplyConfig();
        g_inaQuietConfig = false;
      }
    }
    if (millis() - lastInaTempMs >= INA_DIETEMP_INTERVAL_MS) {
      lastInaTempMs = millis();
      if (g_inaDieRewarm) {
        g_inaDieRewarm = false;
        inaDieWarmup = 0;
        inaDiePrevF = NAN;
      }
      try {
        float tC = INA.getTemperature();
        const bool readOk = (INA.getLastError() == 0);   // a failed transfer returns 0 = 0 C, inside the window below
        if (tC > 256.0f) tC -= 512.0f;   // library reads DIETEMP unsigned; the register is 16-bit two's complement, so the upper half of its 0..511.99°C span is negative
        inaDieTempF = (readOk && tC > -60.0f && tC < 150.0f) ? (tC * 1.8f + 32.0f) : NAN;   // outside the package's own -40..125°C rating = a bad read, not a temperature
      } catch (...) {
        inaDieTempF = NAN;
      }
      // The max uploads daily and never comes down, so it is stricter than the live readout: a value counts only
      // after warm-up AND with the previous sample within INA_DIETEMP_STEP_F (earliest: the 4th sample).
      if (isfinite(inaDieTempF) && inaDieWarmup >= INA_DIETEMP_WARMUP_SAMPLES) {   // the field-drive heat ceiling's input: out of range ages it like a missing read
        g_fdDieTempF = inaDieTempF;
        MARK_FRESH(IDX_INA_DIE_TEMP);
        g_fdDieMs = dataTimestamps[IDX_INA_DIE_TEMP];
      }
      if (!isfinite(inaDieTempF)) {
        inaDiePrevF = NAN;               // bad read re-arms corroboration; the next sample cannot feed the max either
      } else {
        if (inaDieWarmup < INA_DIETEMP_WARMUP_SAMPLES) {
          inaDieWarmup++;
        } else if (isfinite(inaDiePrevF) && fabsf(inaDieTempF - inaDiePrevF) <= INA_DIETEMP_STEP_F) {
          // Second defence: once seeded the max climbs at most INA_DIETEMP_STEP_F per accepted sample, since two
          // IDENTICAL bad reads corroborate each other. A real die can't move faster, so real peaks are never cut.
          float capped = isfinite(inaDieTempMaxF) ? fminf(inaDieTempF, inaDieTempMaxF + INA_DIETEMP_STEP_F)
                                                  : inaDieTempF;
          if (!isfinite(inaDieTempMaxF) || capped > inaDieTempMaxF) inaDieTempMaxF = capped;
        }
        inaDiePrevF = inaDieTempF;
      }
    }
  }

  // ── ADS1115 non-blocking state machine ───────────────────────────────────
  // Sequence {1,0,1,2,1,3}: CH1 gets 3/6 samples (~13 ms apart, up to ~30 ms); full cycle ~40 ms. ADS_WAIT is a
  // time-based 3 ms wait, no isConversionDone() I2C poll; the next conversion triggers back-to-back at the end of
  // ADS_READ_RESULT. ft_rai_ads_state measures cost per state step, the right unit for a non-blocking machine.
  unsigned long now = millis();

  if (ADS1115Disconnected != 0) {
    // §1.4: re-init every 30 s while disconnected; the channels hold their last committed values and
    // go stale, RPM reads as a stopped engine. The BMP388 block below still runs.
    static unsigned long lastAdsRetryMs = 0;
    if (now - lastAdsRetryMs >= 30000UL) {
      lastAdsRetryMs = now;
      if (adc.testConnection()) {
        adsApplyConfig();
        adsState = ADS_IDLE;
        ADS1115Disconnected = 0;
        adsLastStepMs = now;   // the wall-clock stale rules count from here, so the 30 s-old held values stay stale until the first real commit
        queueConsoleMessage("ADS1115 responding again — re-initialized; engine speed, alternator current, second battery voltage and thermistor reads resumed");
      } else {
        queueConsoleMessage("ADS1115 not responding — engine speed reads 0, alternator current / second battery voltage / thermistor are stale; retrying in 30 s");
      }
    }
  } else
  TIMED_CALL(ft_rai_ads_state, ([&]() {
               switch (adsState) {

                 case ADS_IDLE:
                   adsTriggeredChannel = adsCurrentChannel;
                   adc.setMux(adsMuxCodes[adsTriggeredChannel]);
                   adc.triggerConversion();
                   adsStateEntered = millis();  // capture AFTER triggerConversion() write completes
                   adsState = ADS_WAIT;
                   break;

                 case ADS_WAIT:
                   // Time-based ready check — eliminates isConversionDone() I²C poll (requestFrom blindspot)
                   // 860 SPS = 1.16ms/conversion; 3ms gives millis() granularity margin
                   if (now - adsStateEntered >= ADS_CONVERSION_MS) {
                     adsState = ADS_READ_RESULT;
                   }
                   break;

                 case ADS_READ_RESULT:
                   {
                     // Read the conversion register directly: ADS_WAIT's fixed ADS_CONVERSION_MS wait covers the
                     // conversion and the OS bit is never polled; adc.getConversion() would spin on it, blocking the loop
                     Wire.beginTransmission(0x48);
                     Wire.write(ADS1115_REG_POINTER_CONVERT);
                     uint32_t _ads_t0 = (uint32_t)esp_timer_get_time();
                     uint8_t endStatus = Wire.endTransmission(false);
                     uint8_t bytesReceived = Wire.requestFrom((uint8_t)0x48, (uint8_t)2);
                     uint32_t _ads_t2 = (uint32_t)esp_timer_get_time();

                     // Diagnostic: log when the read stalls >5ms. Total only: endTransmission(false) does no bus I/O in
                     // core 3.3.8 (the transfer happens inside requestFrom), so a split would always show endTx ~0.
                     if (_ads_t2 - _ads_t0 > 5000) {
                       adsSlowReadCount++;
                       Serial.printf("ADS slow read #%lu ch%d: total=%luus\n",
                                     (unsigned long)adsSlowReadCount, adsTriggeredChannel,
                                     (unsigned long)(_ads_t2 - _ads_t0));
                     }

                     bool readOK = (endStatus == 0) && (bytesReceived == 2) && (Wire.available() >= 2);

                     adsLastStepMs = millis();   // the state machine is stepping: the wall-clock stale backstops may count
                     if (readOK) {
                       const uint8_t hi = Wire.read();   // two statements: the operands of | are unsequenced
                       const uint8_t lo = Wire.read();
                       Raw = (int16_t)(((uint16_t)hi << 8) | lo);
                     } else {
                       // Drain whatever is in the buffer to leave I2C bus clean
                       while (Wire.available()) Wire.read();
                       if (adsTriggeredChannel < 4 && adsMissRun[adsTriggeredChannel] < 255) adsMissRun[adsTriggeredChannel]++;
                       adsI2CErrorCount++;
                       queueConsoleMessage("ADS1115 I2C read error ch" + String(adsTriggeredChannel) + " endStatus=" + String(endStatus) + " bytes=" + String(bytesReceived));
                     }

                     // Track consecutive I²C failures — 5 in a row = chip gone mid-run
                     {
                       static uint8_t adsConsecFails = 0;
                       if (readOK) {
                         adsConsecFails = 0;
                       } else {
                         adsConsecFails++;
                         if (adsConsecFails >= 5) {
                           ADS1115Disconnected = 1;
                           queueConsoleMessage("ADS1115 declared disconnected after 5 consecutive I2C failures");
                           adsConsecFails = 0;
                         }
                       }
                     }

                     // CRITICAL: Use adsTriggeredChannel, NOT adsSequenceIndex!
                     if (readOK) {
                       switch (adsTriggeredChannel) {
                         case 0:
                           {
                             // Commit-on-valid (§10.2): BatteryV holds its last good value through a bad read and
                             // goes stale, which REASON_VOLTAGE2_STALE acts on.
                             float v0 = Raw / 32768.0 * 6.144 * 21.0401;  // divider 1,000,000Ω / 49.9kΩ, scale ≈21.0401
                             if (v0 > 5.0 && v0 < fminf(125.0f, 70.0f * ((float)SYSTEM_VOLTAGE_CLASS / 12.0f))) {  // Sanity check — ceiling scales with class, capped near the ADS divider range
                               Channel0V = v0;
                               BatteryV = v0;
                               MARK_FRESH(IDX_BATTERY_V);
                               battVFreshFlag = true;
                               adsGapUpdate(0, now);  // CH0 battV inter-sample gap meter
                               aggBattV.add(BatteryV);
                               adsMissRun[0] = 0;
                             } else if (adsMissRun[0] < 255) {
                               adsMissRun[0]++;
                             }
                           }
                           break;

                           // case 1:
                           //   //Clamp On Sensor QNHCK1-21
                           //   Channel1V = Raw / 32768.0 * 6.144 * 2.0;  // divider is 768kΩ / 768kΩ, ratio = 0.5, scale = 2.000
                           //   MeasuredAmps = (Channel1V - 2.5) * 100;   // alternator current

                           //   if (InvertAltAmps == 1) {
                           //     MeasuredAmps = MeasuredAmps * -1;  // swap sign if necessary
                           //   }
                           //   MeasuredAmps = MeasuredAmps - AlternatorCOffset;
                           //   // Apply dynamic zero correction only when enabled
                           //   if (AutoAltCurrentZero == 1) {
                           //     MeasuredAmps = MeasuredAmps - DynamicAltCurrentZero;
                           //   }

                           //   if (MeasuredAmps > -500 && MeasuredAmps < 500) {  // Sanity check
                           //     MARK_FRESH(IDX_MEASURED_AMPS);
                           //     ch1FreshFlag = true;  // Signal PID that fresh current data is available
                           //   }


                         case 1:
                           ch1_record(millis());
                           //Clamp On Sensor QNHCK1-21
                           Channel1V = Raw / 32768.0 * 6.144 * 2.0;  // divider is 768kΩ / 768kΩ, ratio = 0.5, scale = 2.000
                           // Scale factor: sensor outputs 2.5V±2V over its rated range
                           // 0=±200A→100 A/V, 1=±300A→150 A/V, 2=±500A→250 A/V
                           {
                             static const float kAmpScale[]  = {100.0f, 150.0f, 250.0f};
                             static const float kSanityLim[] = {250.0f, 370.0f, 600.0f};
                             // Lower bound is 20 % of full scale, not the mirror of the upper: an alternator can't source
                             // negative current beyond offset and noise, while an unplugged sensor reads -250 / -375 / -625 A
                             // (0 V in) and a reversed clamp reads the current negated.
                             static const float kNegLim[]    = {40.0f, 60.0f, 100.0f};
                             int rIdx = (AmpSensorRange >= 0 && AmpSensorRange <= 2) ? AmpSensorRange : 1;
                             float ampsCand = (Channel1V - 2.5f) * kAmpScale[rIdx];

                           if (InvertAltAmps == 1) {
                             ampsCand = ampsCand * -1;
                           }
                           ampsCand = ampsCand - AlternatorCOffset;
                           if (AutoAltCurrentZero == 1) {
                             ampsCand = ampsCand - DynamicAltCurrentZero;
                           }

                           // Out of range = sensor unpowered/unplugged: never published. MeasuredAmps holds, the UI greys
                           // it by age, and REASON_CURRENT_STALE cuts the field after 75 rejected samples (~1 s; 10 s with the field off).
                           const bool ampsSane = ampsCand > -kNegLim[rIdx] && ampsCand < kSanityLim[rIdx];
                           g_altAmpsOutOfRange = !ampsSane;
                           if (ampsSane) adsMissRun[1] = 0;
                           else if (adsMissRun[1] < 255) adsMissRun[1]++;
                           {
                             static bool ampsWasSane = true;
                             if (ampsSane != ampsWasSane) {
                               ampsWasSane = ampsSane;
                               if (ampsSane) queueConsoleMessageF("Alternator current sensor back in range (%.1f A)", ampsCand);
                               else          queueConsoleMessageF("Alternator current sensor out of range: %.2f V in = %.0f A, reading ignored", Channel1V, ampsCand);
                             }
                           }

                           if (ampsSane) {
                             MeasuredAmps = ampsCand;
                             MARK_FRESH(IDX_MEASURED_AMPS);
                             if (!IgnoreAltCurrent && !LimpHome) wmIgnUpdate(wmIgn_amps, MeasuredAmps);  // ignition-cycle watermark
                             aggAltCur.add(MeasuredAmps);
                             ch1FreshFlag = true;  // Signal PID that fresh current data is available
                             // ── EMA filter ─────────────────────────────────────────────────────────
                             // Output PID EMA (OutputPIDFilterTC → g_pidI_filtered), the signal the CC loop acts on.
                             // iExcess has its own EMA (mExcessEma) on raw MeasuredAmps.
                             {
                               static bool amps_filter_init = false;
                               static uint32_t lastAmpsFilterMs = 0;
                               if (!amps_filter_init) {
                                 g_pidI_filtered = MeasuredAmps;
                                 amps_filter_init = true;
                               } else {
                                 float dt_f = fmaxf(1.0f, (float)(now - lastAmpsFilterMs));
                                 float alpha_pid = dt_f / (OutputPIDFilterTC + dt_f);
                                 g_pidI_filtered = alpha_pid * MeasuredAmps + (1.0f - alpha_pid) * g_pidI_filtered;
                               }
                               lastAmpsFilterMs = now;
                             }
                           }

                           // ── Current amplitude ring + moving averages ──────────────────────────────
                           // Feeds MA and dI/dt to the fast current rise supervisor (AdjustFieldLearnMode).
                           if (ampsSane) {
                             uint32_t now_i = millis();
                             iAmpRing[iAmpHead] = { now_i, MeasuredAmps };
                             iAmpHead = (iAmpHead + 1) % I_RING_SIZE;
                             if (iAmpCount < I_RING_SIZE) iAmpCount++;

                             // MA(N) for the Output Current PID signal only (iExcess uses its own EMA).
                             {
                               int n_pid = OutputPIDMA_N < (int)iAmpCount ? OutputPIDMA_N : (int)iAmpCount;
                               if (n_pid < 1) n_pid = 1;
                               float sum_pid = 0.0f;
                               for (int k = 0; k < n_pid; k++) {
                                 uint8_t idx = (iAmpHead + I_RING_SIZE - 1 - k) % I_RING_SIZE;
                                 sum_pid += iAmpRing[idx].val;
                               }
                               g_pidMA_N = sum_pid / (float)n_pid;
                             }
                           }

                           // ── cvLog: write here, tied to actual CH1 sample arrival ──────────────────
                           // Control-state globals (cv_I, Icv, etc.) reflect the previous control tick —
                           // one-tick lag is acceptable for analysis.
                           cvLog_tick(millis());

                           if (ampsSane && !IgnoreAltCurrent && !LimpHome) {
                             if (MeasuredAmps > MeasuredAmpsMax)         { MeasuredAmpsMax         = MeasuredAmps; }
                             if (MeasuredAmps > MeasuredAmpsMax_AllTime) { MeasuredAmpsMax_AllTime = MeasuredAmps; }
                           }
                           }  // end AmpSensorRange scale block
                           break;

                         case 2:
                           {
                           // Commit-on-valid (§10.3): the candidate lives in rpmCand until it passes every check;
                           // RPM, RPMMax and the lifetime maximum only ever see committed values.
                           float rpmCand = Raw / 32768.0 * 2 * 6.144 * RPMScalingFactor;
                           // DEBUG, RPM-glitch hunt (remove once the root cause is found): logs a lone ~0 -> high jump with the
                           // raw ADS code. endStatus=0/bytes=2 = a clean read of a bad conversion (incomplete or mux carryover).
                           {
                             static float prevRPMdbg = 0.0f;
                             if (prevRPMdbg < 100.0f && rpmCand > 1000.0f) {
                               queueConsoleMessageF("RPM GLITCH: RPM=%d rawCode=%d (0x%04X) scale=%d endStatus=%d bytes=%d mux=0x%04X",
                                                    (int)rpmCand, (int)Raw, (uint16_t)Raw, RPMScalingFactor,
                                                    (int)endStatus, (int)bytesReceived, (unsigned)adsMuxCodes[adsTriggeredChannel]);
                               Serial.printf("RPM GLITCH: RPM=%d rawCode=%d (0x%04X) scale=%d endStatus=%d bytes=%d mux=0x%04X\n",
                                             (int)rpmCand, (int)Raw, (uint16_t)Raw, RPMScalingFactor,
                                             (int)endStatus, (int)bytesReceived, (unsigned)adsMuxCodes[adsTriggeredChannel]);
                             }
                             prevRPMdbg = rpmCand;
                           }
                           // Lone-sample glitch rejection: a real start ramps over >= 2 samples (~40 ms apart); a single
                           // < 100 -> > 1000 jump is field-PWM pickup at shutdown or ADS mux carryover. Hold the last value for
                           // one sample, accept on the second high read. The held value is stamped fresh (spin-down / zero cuts
                           // and the low-RPM gate without tach-lie armed count it as low) but leaves rpmUnheldReadMs alone.
                           bool rpmHeld = false;
                           {
                             static float rpmLastAccepted = 0.0f;
                             static bool rpmJumpPending = false;
                             if (rpmLastAccepted < 100.0f && rpmCand > 1000.0f && !rpmJumpPending) {
                               rpmJumpPending = true;
                               rpmCand = rpmLastAccepted;
                               rpmHeld = true;
                             } else {
                               rpmJumpPending = false;
                               rpmLastAccepted = rpmCand;
                             }
                           }
                           if (rpmCand < 100 || frtTachMasked()) {
                             rpmCand = 0;
                           }
                           if (rpmCand >= 0 && rpmCand < 10000) {  // Sanity check
                             Channel2V = rpmCand;
                             RPM = rpmCand;
                             if (IgnoreRPM == 0 && !LimpHome) {   // an ignored tach is by the owner's word untrustworthy; RPMMax_AllTime has no reset path
                               if (RPM > RPMMax)         { RPMMax         = RPM; }
                               if (RPM > RPMMax_AllTime) { RPMMax_AllTime = RPM; }
                             }
                             MARK_FRESH(IDX_RPM);
                             if (!rpmHeld) rpmUnheldReadMs = (uint32_t)dataTimestamps[IDX_RPM];
                             if (IgnoreRPM == 0 && !LimpHome) wmIgnUpdate(wmIgn_RPM, RPM);  // ignition-cycle watermark
                             adsGapUpdate(2, now);  // CH2 RPM inter-sample gap meter
                             aggRpm.add(RPM);
                             adsMissRun[2] = 0;
                           } else if (adsMissRun[2] < 255) {
                             adsMissRun[2]++;
                           }
                           }
                           break;

                         case 3:
                           // Channel3V = plain volts at the ADC pin. ADS1115 gain ±6.144V FSR;
                           // real signal range is 0-3.3V per docs/hardware/analoginputsADS1115.md.
                           Channel3V = Raw / 32768.0 * 6.144;

                           // Lowest legitimate V_node is 0.134 V (NTC at -40 °C); units ship with a ground jumper on Channel 3
                           // (0 V), so a 0.05 V floor separates "no usable sensor" from any real reading.
                           // Commit-on-valid (§10.4): temperatureThermistor holds its last reading and goes stale.
                           if (Channel3V < 0.05f) break;

                           {
                           float thermC = thermistorTempC(Channel3V);
                           if (thermC <= -98.5f) {  // -99.0f error sentinel (°C domain) — converting it would yield -146°F, which passes every != -99 check downstream
                             break;
                           }
                           int thermF = (int)(thermC * 1.8f + 32.0f);  // °C → °F

                           if (Channel3V > 0 && Channel3V < 3.3f) {  // legitimate ADC range
                             MARK_FRESH(IDX_CHANNEL3V);
                             aggCh3.add(Channel3V);
                           }
                           if (thermF > -58 && thermF < 392) {  // °F bounds
                             temperatureThermistor = thermF;
                             MARK_FRESH(IDX_THERMISTOR_TEMP);

                             if (temperatureThermistor > MaxTemperatureThermistor)         MaxTemperatureThermistor         = temperatureThermistor;
                             if (temperatureThermistor > MaxTemperatureThermistor_AllTime) MaxTemperatureThermistor_AllTime = temperatureThermistor;
                           }
                           }
                           break;
                       }
                     }

                     // Sequence — CH1 gets 3 of 6 slots, worst-case gap = 2 conversion cycles
                     static const uint8_t adsSeq[] = { 1, 0, 1, 2, 1, 3 };
                     static const uint8_t adsSeqLen = 6;

                     static uint8_t adsSeqIdx = 0;
                     adsSeqIdx = (adsSeqIdx + 1) % adsSeqLen;
                     adsCurrentChannel = adsSeq[adsSeqIdx];

                     // Back-to-back trigger if >= 2 ms since this conversion was triggered (always true at 860 SPS and
                     // ~3 ms loop cadence); otherwise fall back to ADS_IDLE, which protects WiFi.
                     if (millis() - adsStateEntered >= 2) {
                       adsTriggeredChannel = adsCurrentChannel;
                       adc.setMux(adsMuxCodes[adsTriggeredChannel]);
                       adc.triggerConversion();
                       adsStateEntered = millis();
                       adsState = ADS_WAIT;
                     } else {
                       adsState = ADS_IDLE;
                     }
                     break;
                   }
               }
             }()));

  // §10.2 / §10.3 / §1.4: stale rules counted in ADS cycles (a long loop pass is not a dead input), with a 3 s
  // wall-clock backstop that counts only while the state machine steps. CH0: 4 cycles -> REASON_VOLTAGE2_STALE /
  // mask bit 4. CH2: 10 cycles, or no ADS1115, reads as a stopped engine for every consumer. CH1: 75 cycles (~1 s) ->
  // REASON_CURRENT_STALE while the field is energized (buildTickSnapshot, which keeps the 10 s wall-clock rule for the rest).
  {
    g_altAmpsRunLost = adsMissRun[1] >= 75;
    uint32_t nowMs = millis();
    bool stepping = (ADS1115Disconnected == 0) && ((uint32_t)(nowMs - adsLastStepMs) < 1000UL);
    uint32_t ageV = (dataTimestamps[IDX_BATTERY_V] == 0) ? nowMs : (nowMs - dataTimestamps[IDX_BATTERY_V]);
    uint32_t ageR = (dataTimestamps[IDX_RPM] == 0) ? nowMs : (nowMs - dataTimestamps[IDX_RPM]);
    g_battVStale = (ADS1115Disconnected != 0) || adsMissRun[0] >= 4 || (stepping && ageV > 3000UL);
    if (ADS1115Disconnected != 0 || adsMissRun[2] >= 10 || (stepping && ageR > 3000UL)) RPM = 0;
  }

  // ── BMP388 forced-mode non-blocking state machine ────────────────────────
  // x32 pressure, x2 temperature, IIR on. Trigger, poll until ready, burst-read once; timed per state step.
  {
    enum BMPState {
      BMP_IDLE,
      BMP_WAIT_READY
    };

    static BMPState bmpState = BMP_IDLE;
    static uint32_t bmpLastCycleMs = 0;
    static uint32_t bmpTriggerMs = 0;
    static bool bmpFirstReadDone = false;

    float temperature, pressure, altitude;

    TIMED_CALL(ft_rai_bmp_state, ([&]() {
                 switch (bmpState) {

                   case BMP_IDLE:
                     // 4 s cycle: max age 4 s, one missed read 8 s, both inside the 10 s DATA_TIMEOUT.
                     if (!BMP388Disconnected && millis() - bmpLastCycleMs >= 4000) {
                       bmp388.startForcedConversion();  // returns immediately if sensor is in sleep
                       bmpTriggerMs = millis();
                       bmpState = BMP_WAIT_READY;
                     }
                     break;

                   case BMP_WAIT_READY:
                     // Non-blocking poll. Returns 0 until data ready, then does the short read.
                     if (bmp388.getMeasurements(temperature, pressure, altitude)) {

                       float newPressure = pressure;  // already hPa / mbar in this library
                       float newTemp = temperature;  // keep in °C; conversion to °F happens at assignment below

                       if (!bmpFirstReadDone) {
                         bmpFirstReadDone = true;  // optional discard of first sample
                       } else {
                         if (isfinite(newPressure) && newPressure > 800.0f && newPressure < 1100.0f) {
                           baroPressure = newPressure;
                           MARK_FRESH(IDX_BARO_PRESSURE);
                         }

                         if (isfinite(newTemp) && newTemp > -40.0f && newTemp < 85.0f) {  // BMP388 rated range in °C
                           ambientTemp = newTemp * 1.8f + 32.0f;  // convert °C to °F for storage
                           MARK_FRESH(IDX_AMBIENT_TEMP);
                           // No derate trigger here: the CV battery-temp derate reads battTempActiveF only,
                           // so board drift cannot move it. buildTickSnapshot carries the sole trigger.
                         }
                       }

                       bmpLastCycleMs = millis();
                       bmpState = BMP_IDLE;
                     } else if (millis() - bmpTriggerMs > 120) {
                       // x32/x2 conversion should be done long before this; timeout just prevents getting stuck
                       static uint32_t lastBMPTimeoutMsg = 0;
                       if (millis() - lastBMPTimeoutMsg > 60000) {
                         Serial.println("BMP388 forced conversion timeout");
                         queueConsoleMessage("BMP388 forced conversion timeout");
                         lastBMPTimeoutMsg = millis();
                       }
                       bmpLastCycleMs = millis();
                       bmpState = BMP_IDLE;
                     }
                     break;
                 }
               }()));
  }

  // IMU FIFO drain runs in drainIMUFifo(), called from loop() after AdjustFieldLearnMode()
}

// ── Demo mode: the field driver's own inputs from the real chips ─────────────
// demoReadSensors calls this every pass. Each read is the matching block above at the same or a slower cadence, into the
// g_fd* globals only. INADisconnected and ADS1115Disconnected keep their entry values, so a chip that dies in demo reads as
// stale; the INA228 alone is re-armed, as below.
static bool demoInaGone = false;   // stands in for the 3 s INADisconnected line in demo: slow poll, no die read, no ADC switch
void demoReadFieldDriveReal() {
  const bool fieldOn = !gpio4IsLow;
  // INA228 bus at inaReadInterval (demoReadSensors keeps the fast/slow ADC switch). The three hardware OV re-arms of
  // _ReadAnalogInputs_inner (§1.4) are repeated here: a chip reset in demo otherwise leaves BOVL at maximum = hardware OV off.
  static uint32_t lastBusMs = 0, lastValidMs = 0, fieldOnMs = 0;
  static uint8_t missRun = 0;
  static bool missRunFieldOn = false, prevFieldOn = false, lastMissI2c = false, missRunHadI2c = false;
  if (INADisconnected == 0 && millis() - lastBusMs >= (demoInaGone ? INA_SLOW_INTERVAL_MS : inaReadInterval)) {
    lastBusMs = millis();
    float busV = INA.getBusVoltage();
    const int busErr = INA.getLastError();
    if (busErr == 0 && demoInaGone) {
      demoInaGone = false;
      missRunHadI2c = false;
      INA.begin();
      inaApplyConfig();
      queueConsoleMessage("INA228 responding again — chip re-initialized, hardware overvoltage protection re-armed");
    }
    if (ShuntLead == 1 && demoRealShunt()) {
      const float shuntMv = INA.getShuntVoltage() * 1000;
      if (INA.getLastError() == 0 && !isnan(shuntMv)) busV -= (InvertBattAmps ? -1.0f : 1.0f) * shuntMv / 1000.0f;
    }
    if ((busErr == 0) && !isnan(busV) && busV > 5.0 && busV < fminf(85.0f, 70.0f * ((float)SYSTEM_VOLTAGE_CLASS / 12.0f))) {
      g_fdBusV = busV;
      lastValidMs = millis();
      if (missRun > 0 && missRunHadI2c) {
        g_inaQuietConfig = true;
        inaApplyConfig();
        g_inaQuietConfig = false;
        queueConsoleMessageF("INA228 back after %u dropped reads — configuration and hardware overvoltage threshold re-applied", (unsigned)missRun);
      }
      missRunHadI2c = false;
      missRun = 0;
    } else {
      lastMissI2c = (busErr != 0);
      if (busErr != 0) missRunHadI2c = true;
      if (missRun == 0) missRunFieldOn = fieldOn;
      if (missRun < 255) missRun++;
    }
  }
  {
    const uint32_t nowMs = millis();
    if (fieldOn && !prevFieldOn) fieldOnMs = nowMs;
    prevFieldOn = fieldOn;
    const uint32_t age = (lastValidMs == 0) ? nowMs : (nowMs - lastValidMs);
    const uint32_t sinceValid = (fieldOn && (nowMs - fieldOnMs) < age) ? (nowMs - fieldOnMs) : age;
    const bool fieldOnRule = fieldOn || (missRun > 0 && missRunFieldOn);
    g_fdBusStale = (INADisconnected != 0) || (missRun >= (fieldOnRule ? 10 : 3)) || (sinceValid > (fieldOnRule ? 1000UL : 5000UL));
    if (lastMissI2c && missRun >= 3 && age > 3000UL) demoInaGone = true;
  }
  static uint32_t lastBovlCheckMs = 0;
  if (INADisconnected == 0 && !demoInaGone && millis() - lastBovlCheckMs >= 30000UL) {
    lastBovlCheckMs = millis();
    const uint16_t bovl = INA.getBusOvervoltageTH();
    if (INA.getLastError() == 0 && bovl != inaExpectedBovlLsb()) {
      queueConsoleMessageF("INA228 hardware overvoltage threshold read back as 0x%04X, expected 0x%04X — re-applying", (unsigned)bovl, (unsigned)inaExpectedBovlLsb());
      g_inaQuietConfig = true;
      inaApplyConfig();
      g_inaQuietConfig = false;
    }
  }
  // Die, 1 Hz. DIETEMP's power-on 0 C is gone long before demo can start; only a re-init since (g_inaDieRewarm) discards again.
  static uint32_t lastDieMs = 0;
  static uint8_t dieDiscard = 0;
  if (INADisconnected == 0 && !demoInaGone && millis() - lastDieMs >= INA_DIETEMP_INTERVAL_MS) {
    lastDieMs = millis();
    if (g_inaDieRewarm) {
      g_inaDieRewarm = false;
      dieDiscard = INA_DIETEMP_WARMUP_SAMPLES;
    }
    float tC = INA.getTemperature();
    const bool readOk = (INA.getLastError() == 0);
    if (tC > 256.0f) tC -= 512.0f;
    if (readOk && tC > -60.0f && tC < 150.0f) {
      if (dieDiscard > 0) {
        dieDiscard--;
      } else {
        g_fdDieTempF = tC * 1.8f + 32.0f;
        g_fdDieMs = millis();
      }
    }
  }
  // Thermistor, only as the alternator temperature: CH3 alone, one conversion per 40 ms (its rate in the full cycle). It drives
  // adsState / adsTriggeredChannel itself, so a conversion in flight at either seam is read as the channel it was.
  if (TempSource == 1 && ADS1115Disconnected == 0) {
    static uint32_t lastThermTrigMs = 0;
    const uint32_t nowMs = millis();
    if (adsState != ADS_IDLE) {
      if (nowMs - adsStateEntered >= ADS_CONVERSION_MS) {
        Wire.beginTransmission(0x48);
        Wire.write(ADS1115_REG_POINTER_CONVERT);
        const uint8_t endStatus = Wire.endTransmission(false);
        const uint8_t n = Wire.requestFrom((uint8_t)0x48, (uint8_t)2);
        if (endStatus == 0 && n == 2 && Wire.available() >= 2) {
          const uint8_t hi = Wire.read();
          const uint8_t lo = Wire.read();
          if (adsTriggeredChannel == 3) {
            const float v = (int16_t)(((uint16_t)hi << 8) | lo) / 32768.0 * 6.144;
            const float c = (v < 0.05f) ? -99.0f : thermistorTempC(v);
            const int f = (int)(c * 1.8f + 32.0f);
            if (c > -98.5f && f > -58 && f < 392) {
              g_fdThermF = f;
              g_fdThermMs = millis();
            }
          }
        } else {
          while (Wire.available()) Wire.read();
        }
        adsState = ADS_IDLE;
      }
    } else if (nowMs - lastThermTrigMs >= 40) {
      lastThermTrigMs = nowMs;
      adsTriggeredChannel = 3;
      adc.setMux(adsMuxCodes[3]);
      adc.triggerConversion();
      adsStateEntered = millis();
      adsState = ADS_WAIT;
    }
  }
}

// ── IMU FIFO Drain ────────────────────────────────────────────────────────────
// drainIMUFifo runs from loop() AFTER AdjustFieldLearnMode so an IMU Wire stall cannot delay control reads.
static void imuRecordI2CError() {
  static uint32_t windowErrors = 0;
  static unsigned long windowStart = 0;
  imu_i2c_error_count++;
  unsigned long now = millis();
  if (windowStart == 0 || now - windowStart >= 60000) {
    windowStart = now;
    windowErrors = 0;
  }
  windowErrors++;
  if (windowErrors >= 10 && imuEnabled) {
    imuEnabled = false;
    queueConsoleMessageF("IMU disabled: %u I2C errors in 60s (total %u). Check IMU wiring.", windowErrors, imu_i2c_error_count);
  }
}

void drainIMUFifo() {
  if (!imuEnabled || (millis() - lastIMUPoll < IMU_POLL_INTERVAL)) return;
  lastIMUPoll = millis();

  TIMED_CALL(ft_rai_imu, ([&]() {
               uint16_t fifo_samples = 0;

               // Read FIFO status (quick operation, ~50 µs)
               if (imu.Get_FIFO_Num_Samples(&fifo_samples) != LSM6DSOX_OK) {
                 imuRecordI2CError();
                 return;
               }

               uint8_t fifo_ovr = 0;
               if (imu.Get_FIFO_Overrun_Status(&fifo_ovr) == LSM6DSOX_OK && fifo_ovr) {
                 imu_fifo_overrun_count++;
                 static bool first_overrun = true;
                 static unsigned long last_overrun_msg = 0;
                 if (first_overrun) {
                   queueConsoleMessageF("IMU FIFO overrun detected (increase drain rate)");
                   first_overrun = false;
                   last_overrun_msg = millis();
                 } else if (millis() - last_overrun_msg > 300000) {
                   queueConsoleMessageF("IMU FIFO overruns: %u total", imu_fifo_overrun_count);
                   last_overrun_msg = millis();
                 }
               }

               if (fifo_samples == 0) return;

               uint16_t samples_to_read = (fifo_samples > MAX_FIFO_DRAIN_PER_POLL)
                                            ? MAX_FIFO_DRAIN_PER_POLL
                                            : fifo_samples;

               uint32_t imuFetchT0 = micros();
               if (imu.Get_FIFO_Sample(fifoBuffer, samples_to_read) != LSM6DSOX_OK) {
                 imuRecordI2CError();
                 return;
               }
               MARK_FRESH(IDX_IMU);   // stamped HERE, not at poll entry: the age must mean "a sample landed", not "we tried"
               uint32_t imuFetchDt = micros() - imuFetchT0;   // time in JUST the FIFO Wire read
               if (imuFetchDt > imuFifoFetchWorstUs) {
                 imuFifoFetchWorstUs = imuFetchDt;
                 imuFifoWorstSamples = samples_to_read;   // bytes-in-flight at the worst fetch (×7 = bytes)
               }

               // Backdate each sample from the batch end by its nominal ODR interval (<1 % error). A shared batch
               // timestamp gave dt_us=0 to all but the first sample and stalled the complementary filter.
               uint32_t batch_end_us = micros();
               constexpr uint32_t ACCEL_INTERVAL_US = 9615;  // 1,000,000 / 104 Hz
               constexpr uint32_t GYRO_INTERVAL_US = 19231;  // 1,000,000 / 52 Hz

               uint16_t accel_in_batch = 0, gyro_in_batch = 0;
               for (uint16_t i = 0; i < samples_to_read; i++) {
                 uint8_t tag = fifoBuffer[i * 7] >> 3;
                 if (tag == TAG_SENSOR_ACCEL) accel_in_batch++;
                 else if (tag == TAG_SENSOR_GYRO) gyro_in_batch++;
               }

               uint16_t accel_idx = 0, gyro_idx = 0;
               for (uint16_t i = 0; i < samples_to_read; i++) {
                 uint8_t raw_tag = fifoBuffer[i * 7];
                 uint8_t tag_sensor = raw_tag >> 3;

                 int16_t raw_x = (int16_t)((fifoBuffer[i * 7 + 2] << 8) | fifoBuffer[i * 7 + 1]);
                 int16_t raw_y = (int16_t)((fifoBuffer[i * 7 + 4] << 8) | fifoBuffer[i * 7 + 3]);
                 int16_t raw_z = (int16_t)((fifoBuffer[i * 7 + 6] << 8) | fifoBuffer[i * 7 + 5]);

                 if (tag_sensor == TAG_SENSOR_ACCEL) {
                   int16_t x = raw_x * ACCEL_X_SIGN;
                   int16_t y = raw_y * ACCEL_Y_SIGN;
                   int16_t z = raw_z * ACCEL_Z_SIGN;
                   uint32_t ts = batch_end_us - (uint32_t)(accel_in_batch - 1 - accel_idx) * ACCEL_INTERVAL_US;
                   pushAccelSample(x, y, z, ts);
                   accel_idx++;

                 } else if (tag_sensor == TAG_SENSOR_GYRO) {
                   int16_t x = raw_x * GYRO_X_SIGN;
                   int16_t y = raw_y * GYRO_Y_SIGN;
                   int16_t z = raw_z * GYRO_Z_SIGN;
                   uint32_t ts = batch_end_us - (uint32_t)(gyro_in_batch - 1 - gyro_idx) * GYRO_INTERVAL_US;
                   pushGyroSample(x, y, z, ts);
                   gyro_idx++;

                 } else if (tag_sensor == TAG_SENSOR_TEMP) {
                   // Temperature samples explicitly ignored — not batching temp in FIFO

                 } else {
                   imu_unknown_tag_count++;
                   static bool unknown_tag_warned = false;
                   if (!unknown_tag_warned) {
                     queueConsoleMessageF("IMU: unknown tag_sensor=%d (raw=0x%02X)", tag_sensor, raw_tag);
                     unknown_tag_warned = true;
                   }
                 }
               }
             }()));
}

bool validateWebFile(const char *filename) {
  esp_task_wdt_reset();  // Feed watchdog before file operations

  Serial.printf("\n=== VALIDATING WEB FILE: %s ===\n", filename);
  Serial.flush();

  File file = webFS.open(filename, "r");
  if (!file) {
    Serial.printf("ERROR: %s - FILE NOT FOUND\n", filename);
    Serial.flush();
    return false;
  }

  size_t fileSize = file.size();
  file.close();
  Serial.printf("File size: %d bytes\n", fileSize);
  Serial.flush();

  // Size sanity check only — the real end-to-end integrity guarantee is the OTA SHA256
  // verified at download time.
  bool valid = (fileSize >= 8);

  if (valid) {
    Serial.printf("SUCCESS: %s - present (%d bytes) ✓\n", filename, fileSize);
  } else {
    Serial.printf("FAILED: %s - missing or too small (%d bytes) ✗\n", filename, fileSize);
  }
  Serial.printf("=== VALIDATION COMPLETE: %s ===\n\n", filename);
  Serial.flush();

  esp_task_wdt_reset();  // Feed watchdog after file operations

  return valid;
}

bool validateWebFilesystem() {
  Serial.println("\n--- Validating all web files ---");
  Serial.flush();

  bool result = true;
  result = validateWebFile("/index.html.gz") && result;
  result = validateWebFile("/styles.css.gz") && result;
  result = validateWebFile("/script.js.gz") && result;
  result = validateWebFile("/uPlot.min.css.gz") && result;
  result = validateWebFile("/uPlot.iife.min.js.gz") && result;

  if (result) {
    Serial.println("--- All web files validated successfully ---");
  } else {
    Serial.println("--- One or more web files FAILED validation (see above) ---");
  }
  Serial.flush();

  return result;
}
bool ensureWebFS() {
  esp_task_wdt_reset();  // Feed watchdog at start

  static bool webMounted = false;
  if (webMounted) {
    Serial.println("Web filesystem already mounted - skipping");
    return true;
  }

  Serial.println("\n========================================");
  Serial.println("=== MOUNTING WEB FILESYSTEM ===");
  Serial.println("========================================");
  Serial.flush();

  const esp_partition_t *running_partition = esp_ota_get_running_partition();
  const esp_partition_t *factory_partition = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);

  bool runningFromFactory = (running_partition == factory_partition);

  Serial.printf("Running from: %s\n", runningFromFactory ? "FACTORY partition" : "OTA partition");
  Serial.flush();

  if (runningFromFactory) {
    Serial.println("Attempting to mount factory_fs...");
    Serial.flush();

    // no format-on-fail: nothing writes factory_fs, so a format only erases the one copy
    if (webFS.begin(false, "/web", 10, "factory_fs")) {
      Serial.println("factory_fs mounted successfully");
      Serial.flush();
      Serial.println("Starting validation of web files...");
      Serial.flush();

      if (validateWebFilesystem()) {
        usingFactoryWebFiles = true;
        Serial.println("\n✓✓✓ SUCCESS: factory_fs validated and mounted ✓✓✓");
        Serial.flush();
        webMounted = true;
        cacheWebAssets();
        if (wdtMainTaskSubscribed) esp_task_wdt_reset();
        return true;
      } else {
        Serial.println("\n✗✗✗ CRITICAL ERROR: Factory web files FAILED validation ✗✗✗");
        Serial.println("This should never happen - factory partition is corrupted!");
        Serial.flush();
        delay(5000);
        return false;
      }
    } else {
      Serial.println("✗✗✗ CRITICAL ERROR: Failed to mount factory_fs ✗✗✗");
      Serial.flush();
      delay(5000);
      return false;
    }

  } else {
    Serial.println("Attempting to mount prod_fs (OTA web files)...");
    Serial.flush();

    if (webFS.begin(true, "/web", 10, "prod_fs")) {
      Serial.println("prod_fs mounted successfully");
      Serial.flush();
      Serial.println("Starting validation of OTA web files...");
      Serial.flush();

      if (validateWebFilesystem()) {
        usingFactoryWebFiles = false;
        Serial.println("\n✓✓✓ SUCCESS: prod_fs validated and mounted ✓✓✓");
        Serial.flush();
        webMounted = true;
        cacheWebAssets();
        if (wdtMainTaskSubscribed) esp_task_wdt_reset();
        return true;

      } else {
        Serial.println("\n✗✗✗ VALIDATION FAILED: prod_fs is corrupted! ✗✗✗");
        Serial.println("OTA web files are corrupted or incomplete");
        Serial.println("Triggering factory rollback in 5 seconds...");
        Serial.println("You will see which file(s) failed validation above ^^^");
        Serial.flush();

        webFS.end();
        queueConsoleMessage("CRITICAL: prod_fs corrupted, forcing factory rollback");
        clearOta0Record();  // the factory boot must not bring this install back

        delay(5000);

        Serial.println("NOW REBOOTING TO FACTORY FIRMWARE...");
        Serial.flush();
        delay(1000);

        esp_ota_mark_app_invalid_rollback_and_reboot();
      }
    }

    Serial.println("\n--- prod_fs mount failed, trying factory_fs fallback ---");
    Serial.flush();

    if (webFS.begin(false, "/web", 10, "factory_fs")) {
      Serial.println("factory_fs mounted successfully (fallback)");
      Serial.flush();
      Serial.println("Starting validation of factory web files (fallback)...");
      Serial.flush();

      if (validateWebFilesystem()) {
        usingFactoryWebFiles = true;
        Serial.println("\n✓✓✓ SUCCESS: factory_fs validated and mounted (fallback from prod_fs) ✓✓✓");
        Serial.flush();
        webMounted = true;
        cacheWebAssets();
        if (wdtMainTaskSubscribed) esp_task_wdt_reset();
        return true;

      } else {
        Serial.println("\n✗✗✗ CATASTROPHIC ERROR: Both web filesystems are corrupted! ✗✗✗");
        Serial.println("prod_fs: FAILED");
        Serial.println("factory_fs: FAILED");
        Serial.println("System cannot continue - halting in 10 seconds");
        Serial.flush();
        webFS.end();
        delay(10000);
        return false;
      }
    }

    Serial.println("✗✗✗ ERROR: Could not mount any web filesystem ✗✗✗");
    Serial.flush();
    delay(5000);
    return false;
  }
}
void switchToFactoryWebFiles() {
  webFS.end();
  usingFactoryWebFiles = true;
  if (!webFS.begin(false, "/web", 10, "factory_fs")) {  // no format: see ensureWebFS
    Serial.println("ERROR: Failed to mount factory web files");
    events.send("CRITICAL: Failed to mount factory web files", "console", millis());
  } else {
    Serial.println("Switched to factory web files");
    events.send("Switched to factory web files for recovery", "console", millis());
  }
}

void calculateDerivedMetrics() {
  // IS_STALE alone reads a never-stamped input as fresh for DATA_TIMEOUT after boot: true wind would be derived from the
  // initialisers and stamped fresh
  auto live = [](int idx) { return IS_SEEN(idx) && !IS_STALE(idx); };
  // Apparent wind with no fresh reading is NAN, as true wind is, so CSV4 carries the empty marker, not the last value or 0
  if (!live(IDX_APPARENT_WIND_SPEED)) ApparentWindSpeedNMEA = NAN;
  if (!live(IDX_APPARENT_WIND_ANGLE)) ApparentWindAngleNMEA = NAN;
  // ===== TRUE WIND CALCULATION =====
  // Derive from apparent only when no upstream true-wind PGN is fresh.
  const uint32_t twUp = trueWindUpstreamMs;
  const bool upstreamTrueWind = (twUp != 0) && (millis() - twUp <= DATA_TIMEOUT);
  if (live(IDX_APPARENT_WIND_SPEED) && live(IDX_APPARENT_WIND_ANGLE) &&
      (live(IDX_STW_NMEA) || live(IDX_SOG_NMEA)) && live(IDX_HEADING_NMEA) &&
      !upstreamTrueWind) {

    float awaRad = ApparentWindAngleNMEA * PI / 180.0;

    // True wind = Apparent wind - Boat motion vector
    float awsX = ApparentWindSpeedNMEA * sin(awaRad);  // Apparent wind X component
    float awsY = ApparentWindSpeedNMEA * cos(awaRad);  // Apparent wind Y component

    // Boat speed lies along heading (Y). Prefer STW (removes current), fall back to SOG.
    float boatSpeedTW = (!IS_STALE(IDX_STW_NMEA) && !isnan(STWNMEA)) ? STWNMEA : SOGNMEA;
    float twsX = awsX;
    float twsY = awsY - boatSpeedTW;

    TrueWindSpeedNMEA = sqrt(twsX * twsX + twsY * twsY);
    TrueWindAngleNMEA = atan2(twsX, twsY) * 180.0 / PI;

    if (TrueWindAngleNMEA < 0) TrueWindAngleNMEA += 360.0;

    MARK_FRESH(IDX_TRUE_WIND_SPEED);
    MARK_FRESH(IDX_TRUE_WIND_ANGLE);
  } else if (IS_STALE(IDX_TRUE_WIND_SPEED) && IS_STALE(IDX_TRUE_WIND_ANGLE)) {
    // No upstream true PGN AND no apparent-derived path — clear to NAN.
    TrueWindSpeedNMEA = NAN;
    TrueWindAngleNMEA = NAN;
  }
  // (else: bus is providing true wind directly via WindSpeed PGN handler, or the last derived value is not stale yet — leave it alone)

  // ===== LEEWAY CALCULATION =====
  if (!IS_STALE(IDX_HEADING_NMEA) && !IS_STALE(IDX_COG_NMEA)) {
    LeewayNMEA = HeadingNMEA - COGNMEA;

    if (LeewayNMEA > 180.0) LeewayNMEA -= 360.0;
    if (LeewayNMEA < -180.0) LeewayNMEA += 360.0;

    MARK_FRESH(IDX_LEEWAY);
  } else {
    LeewayNMEA = NAN;
  }

  // ===== VELOCITY MADE GOOD (two independent values, both always computed — no mode toggle) =====
  // VMGNMEA   = VMG toward the manual target bearing: SOG·cos(targetBearing − COG).
  // VMGUpwind = VMG to windward: SOG·cos(TWA). TrueWindAngleNMEA is boat-relative, so NO COG term.
  if (!IS_STALE(IDX_SOG_NMEA) && !IS_STALE(IDX_COG_NMEA) && VMGTargetBearing >= 0) {
    float bearingDiff = (VMGTargetBearing - COGNMEA) * PI / 180.0;
    VMGNMEA = SOGNMEA * cos(bearingDiff);
    MARK_FRESH(IDX_VMG);
  } else {
    VMGNMEA = NAN;  // no manual target set, or SOG/COG stale
  }
  if (!IS_STALE(IDX_SOG_NMEA) && !IS_STALE(IDX_TRUE_WIND_ANGLE)) {
    VMGUpwind = SOGNMEA * cos(TrueWindAngleNMEA * PI / 180.0);
  } else {
    VMGUpwind = NAN;  // need boat speed + true wind angle
  }
  // Session min/max watermarks for both VMGs (dashboard ↑/↓ sidebars)
  wmIgnUpdate(wmIgn_VMGman, VMGNMEA);
  wmIgnUpdate(wmIgn_VMGup, VMGUpwind);
  // Lifetime best upwind VMG — sailboats only, and only while the engine is off by the sailing-stats rule (sailingEngineOff,
  // which honors an ignored tach), so motoring can't pad the record.
  if (boatIsSail() && isfinite(VMGUpwind) && sailingEngineOff() && VMGUpwind > best_upwind_vmg_alltime) {
    best_upwind_vmg_alltime = VMGUpwind;
  }

  // ===== SUSTAINED TRUE WIND → BEAUFORT & GALE =====
  // 2-min time-aware EWMA (US NWS "sustained wind"). Beaufort and the gale detector use it, not the gust: a 34 kt gust
  // isn't a gale, and a brief lull inside a 40 kt blow doesn't end one. Stale true wind can't confirm a gale: the run ends.
  if (!IS_STALE(IDX_TRUE_WIND_SPEED)) {
    static uint32_t lastSustainedMs = 0;
    uint32_t nowMs = millis();
    if (isnan(sustainedTWS) || lastSustainedMs == 0) {
      sustainedTWS = TrueWindSpeedNMEA;                 // seed on first valid sample (or after a data gap)
    } else {
      float dt = (nowMs - lastSustainedMs) / 1000.0f;   // seconds since last update
      float alpha = dt / (120.0f + dt);                 // 120 s time constant
      sustainedTWS += alpha * (TrueWindSpeedNMEA - sustainedTWS);
    }
    lastSustainedMs = nowMs;

    if (sustainedTWS >= 34.0f) {                         // Beaufort 8 — gale, on the sustained average
      if (!galeActive) { galeActive = true; galeStartMs = nowMs; }
      currentGaleMinutes = (nowMs - galeStartMs) / 60000.0f;
      float galeHrs = currentGaleMinutes / 60.0f;
      if (galeHrs > longest_gale_duration_hours_alltime) longest_gale_duration_hours_alltime = galeHrs;
    } else {
      galeActive = false;
      currentGaleMinutes = 0;
    }
  } else {
    galeActive = false;     // true wind unavailable — can't prove a gale; end the run, hold last sustainedTWS for display
    currentGaleMinutes = 0;
  }
}
void saveFuelTableToNVS() {
  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open("fuel", NVS_READWRITE, &nvs_handle);
  if (err != ESP_OK) {
    queueConsoleMessage("Failed to open NVS for fuel table");
    Serial.println("DEBUG: Failed to open NVS!");
    return;
  }
  nvs_set_blob(nvs_handle, "fuelRPM", fuelTableRPM, sizeof(fuelTableRPM));
  Serial.print("DEBUG: Writing fuelTableGPH blob (");
  nvs_set_blob(nvs_handle, "fuelGPH", fuelTableGPH, sizeof(fuelTableGPH));
  nvs_commit(nvs_handle);
  nvs_close(nvs_handle);
}

void loadFuelTableFromNVS() {
  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open("fuel", NVS_READONLY, &nvs_handle);
  if (err != ESP_OK) {
    queueConsoleMessage("Fuel: No saved table, using defaults");
    return;
  }

  size_t required_size = sizeof(fuelTableRPM);
  err = nvs_get_blob(nvs_handle, "fuelRPM", fuelTableRPM, &required_size);
  if (err != ESP_OK) {
    Serial.println("DEBUG: Failed to load fuelRPM from NVS");
    nvs_close(nvs_handle);
    return;
  }

  required_size = sizeof(fuelTableGPH);
  err = nvs_get_blob(nvs_handle, "fuelGPH", fuelTableGPH, &required_size);
  if (err != ESP_OK) {
    Serial.println("DEBUG: Failed to load fuelGPH from NVS");
  }
  nvs_close(nvs_handle);
}

bool ensureLittleFS() {
  if (littleFSMounted) {
    return true;
  }

  Serial.println("Initializing LittleFS...");

  // Start clean
  LittleFS.end();

  // Use formatOnFail=TRUE (first parameter)
  if (!LittleFS.begin(true, "/littlefs", 20, "userdata")) {
    Serial.println("CRITICAL: LittleFS begin failed even with formatOnFail=true");
    littleFSMounted = false;
    return false;
  }

  if (!fsMutex) {
    fsMutex = xSemaphoreCreateMutex();  // MUST be a mutex (priority inheritance + ownership)
    if (!fsMutex) {
      Serial.println("CRITICAL: fsMutex creation failed");
      littleFSMounted = false;
      return false;
    }
    // Do NOT xSemaphoreGive() a mutex here.
  }


  Serial.println("LittleFS mounted successfully");
  Serial.printf("Total: %u Used: %u\n",
                (unsigned)fsTotalBytes(),
                (unsigned)fsUsedBytes());
  littleFSMounted = true;
  return true;
}



void ensurePreferredBootPartition() {
  //Boot partition selection. ota_0 is promoted only when it holds the image a completed, RSA-verified install
  //recorded (recordOta0AsVerified): the bootloader's structural checks can't tell an unverified image apart.
  //GPIO41 held at boot forces factory, clears the staged-update flags and drops the record (emergency path).
  const esp_partition_t *ota0_partition = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, NULL);
  const esp_partition_t *factory_partition = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
  const esp_partition_t *current_boot = esp_ota_get_boot_partition();
  const esp_partition_t *running = esp_ota_get_running_partition();

  // Check GPIO41 for manual factory reset
  pinMode(41, INPUT_PULLUP);
  bool forceFactory = (digitalRead(41) == LOW);

  if (forceFactory) {
    // Clear any pending update flags to prevent boot loops. They live in the "update_req" namespace;
    // erasing "storage" instead would let an armed staged update survive the recovery jumper.
    clearPendingUpdateNVS();
    clearOta0Record();


    if (current_boot != factory_partition) {
      esp_ota_set_boot_partition(factory_partition);
      Serial.println("Boot: GPIO41 forced factory partition - restarting...");
      events.send("Boot: GPIO41 forced factory partition - restarting...", "console", millis());
      Serial.printf("GPIO41 state: %d\n", digitalRead(41));
      delay(1500);
      ESP.restart();
    } else {
      Serial.println("Boot: GPIO41 detected - staying in factory mode");
      events.send("Boot: GPIO41 detected - staying in factory mode", "console", millis());
      Serial.printf("GPIO41 status: %d\n", digitalRead(41));
    }


    return;  // <<<< CRITICAL: Exit function, don't run normal logic
  }

  if (running == ota0_partition) {
    // Only a trusted path lands here (verified install, gated promotion, USB flash). Self-record when the record
    // is missing or is for another image, so a later factory boot can bring this one back after an abandoned
    // update. Appended digest only: the bootloader already validated the running image.
    uint8_t rec[32], cur[32];
    bool haveRec = readOta0Record(rec);
    bool matches = haveRec && appImageAppendedDigest(ota0_partition, cur) && memcmp(rec, cur, 32) == 0;
    if (!matches) {
      Serial.println(haveRec ? "Boot: running ota_0 but the verified-install record is for another image - re-recording"
                             : "Boot: running ota_0 without a verified-install record - recording this image");
      recordOta0AsVerified();
    }
    return;
  }

  esp_app_desc_t app_desc;
  bool ota0_valid = (esp_ota_get_partition_description(ota0_partition, &app_desc) == ESP_OK);
  uint8_t rec[32];
  bool haveRecord = readOta0Record(rec);

  if (ota0_valid && haveRecord && ota0MatchesRecord()) {
    if (current_boot != ota0_partition) {
      esp_err_t err = esp_ota_set_boot_partition(ota0_partition);
      if (err == ESP_OK) {
        Serial.println("Boot: ota_0 holds the recorded verified install - switched to ota_0 partition");
        events.send("Boot: Switched to ota_0 partition", "console", millis());
      } else {
        Serial.printf("Boot: esp_ota_set_boot_partition(ota_0) failed: %s - staying on factory\n", esp_err_to_name(err));
        esp_ota_set_boot_partition(factory_partition);
      }
    }
  } else {
    Serial.println(!ota0_valid ? "Boot: ota_0 empty or invalid - staying on factory"
                   : !haveRecord ? "Boot: ota_0 image has no verified-install record - staying on factory"
                                 : "Boot: ota_0 image does not match the verified-install record - staying on factory");
    if (current_boot != factory_partition) {
      esp_ota_set_boot_partition(factory_partition);
      events.send("Boot: ota_0 not promotable, using factory partition", "console", millis());
    }
  }
}
// Settings arm gate for every mutating endpoint. Nothing expires it: only an explicit lock or a reboot clears it.
// With the settings password on, the arm belongs to /armSettings token holders, so the request itself is checked.
bool settingsArmActive(AsyncWebServerRequest *request) {
  if (apPwPending) return false;   // forced change: nothing is unlocked until the owner picks a hotspot password
  return settingsArmHeld(request);
}
// The arm itself, ignoring the forced hotspot-password change. Only a software update and its result poll use it bare:
// an update never waits for the owner's hotspot password, and keeps the same unlock (and settings password) as always.
bool settingsArmHeld(AsyncWebServerRequest *request) {
  // A Victron GX request (gx=1) is never lent a phone's unlock.
  if (request && gxFlagged(request)) return false;
  if (!settingsArmed) return false;
  if (!pwRequired) return true;
  return armTokenValid(request);
}
// Every console line lands here once: the /consolehist.txt history ring, which the live SSE console
// also drains from (consoleSsePending).
static void consoleHistAppend(const char *msg) {
  if (!consoleHist || !msg) return;
  time_t ep = time(nullptr);
  uint32_t nowMs = millis();
  portENTER_CRITICAL(&consoleMux);
  ConsoleHistEntry &h = consoleHist[consoleHistHead];
  h.ms = nowMs;
  h.epoch = ep;
  strncpy(h.msg, msg, CONSOLE_MSG_LEN - 1);
  h.msg[CONSOLE_MSG_LEN - 1] = '\0';
  consoleHistHead = (consoleHistHead + 1) % CONSOLE_HIST_SIZE;
  if (consoleHistCount < CONSOLE_HIST_SIZE) consoleHistCount++;
  if (consoleSsePending < CONSOLE_SSE_BACKLOG) consoleSsePending++;
  portEXIT_CRITICAL(&consoleMux);
}
// printf-style — avoids String heap churn
void queueConsoleMessageF(const char *format, ...) {
  if (otaInProgress) {
    return;  // Skip during OTA
  }
  if (!consoleHist || !format) return;
  char formattedMsg[CONSOLE_MSG_LEN];
  va_list args;
  va_start(args, format);
  vsnprintf(formattedMsg, sizeof(formattedMsg), format, args);
  va_end(args);

  consoleHistAppend(formattedMsg);
}
// Legacy c-string variant — no formatting
void queueConsoleMessage(const char *msg) {
  if (otaInProgress) {
    return;  // Skip during OTA
  }
  if (!consoleHist || !msg) return;

  consoleHistAppend(msg);
}
// Legacy String overload
void queueConsoleMessage(const String &message) {
  if (otaInProgress) {
    return;  // Skip during OTA
  }
  queueConsoleMessage(message.c_str());
}
// Copy the oldest unsent ring line out under the lock (the SSE send must happen outside it). False when none.
bool popConsoleMessage(char *out) {
  if (!consoleHist || !out) return false;

  bool got = false;
  portENTER_CRITICAL(&consoleMux);
  if (consoleSsePending > 0) {
    int idx = (consoleHistHead - consoleSsePending + CONSOLE_HIST_SIZE) % CONSOLE_HIST_SIZE;
    strncpy(out, consoleHist[idx].msg, CONSOLE_MSG_LEN - 1);
    out[CONSOLE_MSG_LEN - 1] = '\0';
    consoleSsePending--;
    got = true;
  }
  portEXIT_CRITICAL(&consoleMux);

  return got;
}
void trySendConsoleSSE(bool &sentSomething, unsigned long now) {
  if (sentSomething) return;
  if (sseBacklogged()) return;   // lines wait in the history ring (up to CONSOLE_SSE_BACKLOG) and go out after the link drains
  if (now - lastConsoleMessageTime < CONSOLE_MESSAGE_INTERVAL) return;

  char msg[CONSOLE_MSG_LEN];   // copy under the lock, send outside it — same discipline, one buffer
  int sent = 0;
  while (sent < 5 && popConsoleMessage(msg)) {
    sseSend(msg, "console", true);
    sent++;
  }
  if (sent == 0) return;

  lastConsoleMessageTime = now;
  lastEventSourceSend = now;  // DELETE THIS LINE TO UNTHROTTLE CONSOLE
  sentSomething = true;
}
void initializeNVS() {
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    Serial.println("NVS init issue: erasing NVS and retrying...");
    err = nvs_flash_erase();
    if (err != ESP_OK) {
      Serial.printf("ERROR: Failed to erase NVS (code %d)\n", err);
      return;
    }
    err = nvs_flash_init();
  }
  if (err != ESP_OK) {
    Serial.printf("ERROR: Failed to initialize NVS (code %d)\n", err);
    return;
  }
  Serial.println("NVS initialized successfully");
  queueConsoleMessage("NVS initialized successfully");
}
// Synchronous full write — for setup() and emergency use only.
// Not safe to call from loop() — blocks for up to 200ms.
// Every set in the full save goes through nvsNote; undefined again right after the function.
#define nvs_set_blob(...) nvsNote(nvs_set_blob(__VA_ARGS__))
#define nvs_set_i32(...) nvsNote(nvs_set_i32(__VA_ARGS__))
#define nvs_set_u16(...) nvsNote(nvs_set_u16(__VA_ARGS__))
#define nvs_set_u32(...) nvsNote(nvs_set_u32(__VA_ARGS__))
#define nvs_set_u64(...) nvsNote(nvs_set_u64(__VA_ARGS__))
void saveNVSDataFull() {
  if (importRebootPending) return;   // a records import just wrote these keys; the reboot loads them
  if (hardwarePresent != 1 || demoSeal) return;   // demo mode: the accumulators in RAM are the demo's (exit reloads the real ones)
  uint32_t _nvsT0 = millis();
  nvs_handle_t h;
  esp_err_t err = nvsNote(nvs_open("storage", NVS_READWRITE, &h));
  if (err != ESP_OK) {
    queueConsoleMessage("ERROR: Failed to open NVS");
    Serial.println("ERROR: Failed to open NVS");
    return;
  }
  bool chg = false;
  // NVS checksums a blob from the source buffer, then reads it again to write it; this save also runs on Core 0 (demo entry,
  // /get) while the loop updates these, and a value changed in between is stored with a bad checksum the next read deletes.
  // Each blob goes out from one copy, which is also what its shadow records.
  auto putBlob = [&](const char *key, const auto &live, auto &prev) {
    const auto v = live;
    if (prev == v) return;
    nvs_set_blob(h, key, &v, sizeof(v));
    prev = v;
    chg = true;
  };

  if (prev_ChargedEnergy != (uint32_t)ChargedEnergy)                      { nvs_set_u32(h, "ChargedEnergy",  (uint32_t)ChargedEnergy);                        prev_ChargedEnergy = (uint32_t)ChargedEnergy;                        chg = true; }
  if (prev_DischrgdEnergy != (uint32_t)DischargedEnergy)                    { nvs_set_u32(h, "DischrgdEnergy", (uint32_t)DischargedEnergy);                    prev_DischrgdEnergy = (uint32_t)DischargedEnergy;                    chg = true; }
  if (prev_AltChrgdEnergy != (uint32_t)AlternatorChargedEnergy)             { nvs_set_u32(h, "AltChrgdEnergy", (uint32_t)AlternatorChargedEnergy);             prev_AltChrgdEnergy = (uint32_t)AlternatorChargedEnergy;             chg = true; }
  if (prev_SolarEnergy != (uint32_t)SolarChargedEnergy)                     { nvs_set_u32(h, "SolarEnergy",    (uint32_t)SolarChargedEnergy);                  prev_SolarEnergy = (uint32_t)SolarChargedEnergy;                     chg = true; }
  if (prev_AltFuelUsed != (int32_t)(AlternatorFuelUsed * 10))               { nvs_set_i32(h, "AltFuelUsed",    (int32_t)(AlternatorFuelUsed * 10));             prev_AltFuelUsed = (int32_t)(AlternatorFuelUsed * 10);               chg = true; }
  if (prev_EngineFuel != (int32_t)(EngineFuelUsed * 10))                    { nvs_set_i32(h, "EngineFuel",     (int32_t)(EngineFuelUsed * 10));                 prev_EngineFuel = (int32_t)(EngineFuelUsed * 10);                    chg = true; }
  if (prev_ChargedEnergy_AllTime != (uint32_t)ChargedEnergy_AllTime)        { nvs_set_u32(h, "ChrgdEng_AT",    (uint32_t)ChargedEnergy_AllTime);               prev_ChargedEnergy_AllTime = (uint32_t)ChargedEnergy_AllTime;        chg = true; }
  if (prev_DischrgdEnergy_AllTime != (uint32_t)DischargedEnergy_AllTime)    { nvs_set_u32(h, "DschrgEng_AT",   (uint32_t)DischargedEnergy_AllTime);            prev_DischrgdEnergy_AllTime = (uint32_t)DischargedEnergy_AllTime;    chg = true; }
  if (prev_AltChrgdEnergy_AllTime != (uint32_t)AlternatorChargedEnergy_AllTime) { nvs_set_u32(h, "AltChrgEng_AT", (uint32_t)AlternatorChargedEnergy_AllTime); prev_AltChrgdEnergy_AllTime = (uint32_t)AlternatorChargedEnergy_AllTime; chg = true; }
  if (prev_SolarEnergy_AllTime != (uint32_t)SolarChargedEnergy_AllTime)     { nvs_set_u32(h, "SolarEng_AT",    (uint32_t)SolarChargedEnergy_AllTime);          prev_SolarEnergy_AllTime = (uint32_t)SolarChargedEnergy_AllTime;     chg = true; }
  if (prev_AltFuelUsed_AllTime != (int32_t)(AlternatorFuelUsed_AllTime * 10)) { nvs_set_i32(h, "AltFuel_AT",  (int32_t)(AlternatorFuelUsed_AllTime * 10));    prev_AltFuelUsed_AllTime = (int32_t)(AlternatorFuelUsed_AllTime * 10); chg = true; }
  if (prev_EngineFuel_AllTime != (int32_t)(EngineFuelUsed_AllTime * 10))    { nvs_set_i32(h, "EngFuel_AT",     (int32_t)(EngineFuelUsed_AllTime * 10));        prev_EngineFuel_AllTime = (int32_t)(EngineFuelUsed_AllTime * 10);    chg = true; }
  // Runtime + Cycles
  if (prev_EngineRunTime != (int32_t)EngineRunTime)                         { nvs_set_i32(h, "EngineRunTime",  (int32_t)EngineRunTime);                        prev_EngineRunTime = (int32_t)EngineRunTime;                         chg = true; }
  if (prev_EngineCycles != (int32_t)EngineCycles)                           { nvs_set_i32(h, "EngineCycles",   (int32_t)EngineCycles);                         prev_EngineCycles = (int32_t)EngineCycles;                           chg = true; }
  if (prev_AltOnTime != (int32_t)AlternatorOnTime)                          { nvs_set_i32(h, "AltOnTime",      (int32_t)AlternatorOnTime);                     prev_AltOnTime = (int32_t)AlternatorOnTime;                          chg = true; }
  if (prev_EngineRunTime_AllTime != (int32_t)EngineRunTime_AllTime)         { nvs_set_i32(h, "EngRunTime_AT",  (int32_t)EngineRunTime_AllTime);                prev_EngineRunTime_AllTime = (int32_t)EngineRunTime_AllTime;         chg = true; }
  if (prev_perfSailSeconds != (int32_t)perfSailSeconds)                     { nvs_set_i32(h, "PerfSailSec",    (int32_t)perfSailSeconds);                      prev_perfSailSeconds = (int32_t)perfSailSeconds;                     chg = true; }
  if (prev_perfMotorSeconds != (int32_t)perfMotorSeconds)                   { nvs_set_i32(h, "PerfMotorSec",   (int32_t)perfMotorSeconds);                     prev_perfMotorSeconds = (int32_t)perfMotorSeconds;                   chg = true; }
  if (prev_EngineCycles_AllTime != (int32_t)EngineCycles_AllTime)           { nvs_set_i32(h, "EngCycles_AT",   (int32_t)EngineCycles_AllTime);                 prev_EngineCycles_AllTime = (int32_t)EngineCycles_AllTime;           chg = true; }
  if (prev_AltOnTime_AllTime != (int32_t)AlternatorOnTime_AllTime)          { nvs_set_i32(h, "AltOnTime_AT",   (int32_t)AlternatorOnTime_AllTime);             prev_AltOnTime_AllTime = (int32_t)AlternatorOnTime_AllTime;          chg = true; }
  if (prev_FieldHeatLimS != g_fieldHeatLimS)                                { nvs_set_u32(h, "FieldHeatLimS",  g_fieldHeatLimS);                               prev_FieldHeatLimS = g_fieldHeatLimS;                                chg = true; }
  if (prev_FieldCurLimS != g_fieldCurLimS)                                  { nvs_set_u32(h, "FieldCurLimS",   g_fieldCurLimS);                                prev_FieldCurLimS = g_fieldCurLimS;                                  chg = true; }
  if (prev_FieldHeatLimSes != g_fieldHeatLimSesS)                           { nvs_set_u32(h, "FieldHeatLimSes", g_fieldHeatLimSesS);                           prev_FieldHeatLimSes = g_fieldHeatLimSesS;                           chg = true; }
  if (prev_FieldCurLimSes != g_fieldCurLimSesS)                             { nvs_set_u32(h, "FieldCurLimSes", g_fieldCurLimSesS);                             prev_FieldCurLimSes = g_fieldCurLimSesS;                             chg = true; }
  if (prev_ChargeCycleEnergy != (uint32_t)ChargeCycleEnergy)                { nvs_set_u32(h, "ChrgCycEnergy",  (uint32_t)ChargeCycleEnergy);                    prev_ChargeCycleEnergy = (uint32_t)ChargeCycleEnergy;                chg = true; }
  if (prev_ChargeCycles_AllTime != (int32_t)ChargeCycles_AllTime)           { nvs_set_i32(h, "ChrgCyc_AT",     (int32_t)ChargeCycles_AllTime);                 prev_ChargeCycles_AllTime = (int32_t)ChargeCycles_AllTime;           chg = true; }
  // App-usage lifetime totals (UsgTime_AT = seconds of visible app time). UsageOpenTime_AllTime is a double written on
  // the web task: snapshot under usageMutex (a torn read would be restored as truth); on contention skip, retry next save.
  if (usageMutex && xSemaphoreTake(usageMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    int32_t usgTime  = (int32_t)UsageOpenTime_AllTime;
    int32_t usgOpens = (int32_t)UsageOpens_AllTime;
    int32_t usgDays  = (int32_t)UsageDays_AllTime;
    xSemaphoreGive(usageMutex);
    if (prev_UsageOpenTime_AllTime != usgTime)                              { nvs_set_i32(h, "UsgTime_AT",     usgTime);                                       prev_UsageOpenTime_AllTime = usgTime;                                chg = true; }
    if (prev_UsageOpens_AllTime != usgOpens)                                { nvs_set_i32(h, "UsgOpens_AT",    usgOpens);                                      prev_UsageOpens_AllTime = usgOpens;                                  chg = true; }
    if (prev_UsageDays_AllTime != usgDays)                                  { nvs_set_i32(h, "UsgDays_AT",     usgDays);                                       prev_UsageDays_AllTime = usgDays;                                    chg = true; }
  }
  // Travel + SOC session
  // Distances x100 like the trip keys below (keeps the fraction across reboots); new key names since the scale changed.
  if (prev_TotalDist != (int32_t)(TotalDistance * 100))                     { nvs_set_i32(h, "TotalDist100",   (int32_t)(TotalDistance * 100));                prev_TotalDist = (int32_t)(TotalDistance * 100);                     chg = true; }
  if (prev_AvgSpeed != (int32_t)(AvgSpeed * 100))                           { nvs_set_i32(h, "AvgSpeed",       (int32_t)(AvgSpeed * 100));                     prev_AvgSpeed = (int32_t)(AvgSpeed * 100);                           chg = true; }
  if (prev_TotalDist_AllTime != (int32_t)(TotalDistance_AllTime * 100))     { nvs_set_i32(h, "TotDist100_AT",  (int32_t)(TotalDistance_AllTime * 100));        prev_TotalDist_AllTime = (int32_t)(TotalDistance_AllTime * 100);     chg = true; }
  if (prev_AvgSpeed_AllTime != (int32_t)(AvgSpeed_AllTime * 100))           { nvs_set_i32(h, "AvgSpd_AT",      (int32_t)(AvgSpeed_AllTime * 100));             prev_AvgSpeed_AllTime = (int32_t)(AvgSpeed_AllTime * 100);           chg = true; }
  putBlob("SpdAccum_AT",  speedAccumulator_AllTime,          prev_spdAccum_AllTime);
  if (prev_spdTime_AllTime   != (uint32_t)totalSpeedSampleTime_AllTime)     { nvs_set_u32(h, "SpdTime_AT",     (uint32_t)totalSpeedSampleTime_AllTime);        prev_spdTime_AllTime   = (uint32_t)totalSpeedSampleTime_AllTime;     chg = true; }
  // A Reset Avg Speed the loop has not applied yet saves as zero, or the next boot would bring the old average back.
  { const bool spdRst = avgSpeedResetRequested;
    putBlob("SpdAccum", spdRst ? 0.0 : speedAccumulator, prev_spdAccum);
    const uint32_t spdT = spdRst ? 0u : (uint32_t)totalSpeedSampleTime;
    if (prev_spdTime != spdT) { nvs_set_u32(h, "SpdTime", spdT); prev_spdTime = spdT; chg = true; } }
  if (prev_AvgSOC != (int32_t)(AvgSOC * 100))                               { nvs_set_i32(h, "AvgSOC",         (int32_t)(AvgSOC * 100));                       prev_AvgSOC = (int32_t)(AvgSOC * 100);                               chg = true; }
  // SOC alltime + voltage AllTime accumulators + battery state
  { uint64_t sc = (uint64_t)(socAccumulator_AllTime * 100.0);
    if (prev_socAccum_AllTime != sc)                                         { nvs_set_u64(h, "SocAccum_AT", sc);                                               prev_socAccum_AllTime = sc;                                          chg = true; } }
  if (prev_socTime_AllTime != (uint32_t)totalSocSampleTime_AllTime)         { nvs_set_u32(h, "SocTime_AT",     (uint32_t)totalSocSampleTime_AllTime);          prev_socTime_AllTime = (uint32_t)totalSocSampleTime_AllTime;         chg = true; }
  putBlob("VltAccum_AT",  voltageAccumulator_AllTime,        prev_vltAccum_AllTime);
  if (prev_vltTime_AllTime   != (uint32_t)totalVoltageSampleTime_AllTime)    { nvs_set_u32(h, "VltTime_AT",     (uint32_t)totalVoltageSampleTime_AllTime);      prev_vltTime_AllTime   = (uint32_t)totalVoltageSampleTime_AllTime;    chg = true; }
  if (prev_pwrTime_AllTime   != (uint32_t)totalPoweredTime_AllTime)          { nvs_set_u32(h, "PwrTime_AT",     (uint32_t)totalPoweredTime_AllTime);            prev_pwrTime_AllTime   = (uint32_t)totalPoweredTime_AllTime;          chg = true; }
  if (prev_timeSinceLastOverheat != timeSinceLastOverheat)                  { nvs_set_u64(h, "OvhtSinceMs",    timeSinceLastOverheat);                         prev_timeSinceLastOverheat = timeSinceLastOverheat;                  chg = true; }
  // Never persist provisional pre-seed SOC/coulomb: a persisted value clears the pending flag next boot and skips
  // the seed forever. Both guards: UpdateBatterySOC re-derives SOC from CoulombCount each tick.
  if (!socSeedPending && prev_SOC_percent != (int32_t)SOC_percent)          { nvs_set_i32(h, "SOC_percent",    (int32_t)SOC_percent);                          prev_SOC_percent = (int32_t)SOC_percent;                             chg = true; }
  if (!coulombSeedPending && prev_CoulombCount != (int32_t)CoulombCount_Ah_scaled) { nvs_set_i32(h, "CoulombCount",   (int32_t)CoulombCount_Ah_scaled);               prev_CoulombCount = (int32_t)CoulombCount_Ah_scaled;                 chg = true; }
  // Health + Thermal + Learning
  if (prev_SessionDur != (uint32_t)CurrentSessionDuration)                  { nvs_set_u32(h, "SessionDur",     (uint32_t)CurrentSessionDuration);              prev_SessionDur = (uint32_t)CurrentSessionDuration;                  chg = true; }
  if (prev_MaxLoop != (int32_t)MaxLoopTime)                                  { nvs_set_i32(h, "MaxLoop",        (int32_t)MaxLoopTime);                          prev_MaxLoop = (int32_t)MaxLoopTime;                                 chg = true; }
  if (prev_MinHeap != (int32_t)MinFreeHeap)                                  { nvs_set_i32(h, "MinHeap",        (int32_t)MinFreeHeap);                          prev_MinHeap = (int32_t)MinFreeHeap;                                 chg = true; }
  if (prev_PowerCycles != (int32_t)totalPowerCycles)                        { nvs_set_i32(h, "PowerCycles",    (int32_t)totalPowerCycles);                     prev_PowerCycles = (int32_t)totalPowerCycles;                        chg = true; }
  putBlob("InsulDamage",  CumulativeInsulationDamage,        prev_InsulDamage);
  putBlob("GreaseDamage", CumulativeGreaseDamage,            prev_GreaseDamage);
  putBlob("BrushDamage",  CumulativeBrushDamage,             prev_BrushDamage);
  // Temp-comp zero-correction learned equation (ZERO_DRIFT_TEMPCOMP_SPEC.md). Compare-first → ~1 write/day.
  if (prev_zfValid != zfValid)                                              { nvs_set_i32(h,  "ZFitValid",     zfValid);                                       prev_zfValid = zfValid;                                              chg = true; }
  if (prev_zfSensor != zfSensor)                                            { nvs_set_i32(h,  "ZFitSensor",    zfSensor);                                      prev_zfSensor = zfSensor;                                            chg = true; }
  putBlob("ZFitC",        zfC,                               prev_zfC);
  putBlob("ZFitB",        zfB,                               prev_zfB);
  putBlob("ZFitR2",       zfR2,                              prev_zfR2);
  if (prev_zfLastEpoch != zfLastEpoch)                                      { nvs_set_u32(h,  "ZFitEpoch",     zfLastEpoch);                                   prev_zfLastEpoch = zfLastEpoch;                                      chg = true; }
  putBlob("SailDays_AT",  sailing_days_alltime,              prev_sailing_days_alltime);
  putBlob("SailDist_AT",  sailing_dist_alltime,              prev_sailing_dist_alltime);
  putBlob("AltPwrMax_AT", alt_power_max_alltime_w,           prev_alt_power_max_alltime_w);
  putBlob("SolPwrMax_AT", solar_power_max_alltime_w,         prev_solar_power_max_alltime_w);
  if (prev_imu_capsize_count != imu_capsize_count)                          { nvs_set_u32(h,  "IMU_Capsize",   imu_capsize_count);                              prev_imu_capsize_count = imu_capsize_count;                          chg = true; }
  if (prev_imu_pitchpole_count != imu_pitchpole_count)                      { nvs_set_u32(h,  "IMU_Pitchpol",  imu_pitchpole_count);                           prev_imu_pitchpole_count = imu_pitchpole_count;                      chg = true; }
  if (prev_imu_slam_count_lifetime != imu_slam_count_lifetime)              { nvs_set_u32(h,  "IMU_SlamLife",  imu_slam_count_lifetime);                        prev_imu_slam_count_lifetime = imu_slam_count_lifetime;              chg = true; }
  // Fast alt-current detector lifetime FAULT count (fleet scalar)
  if (prev_faAnomalyCount != faAnomalyCount)                                { nvs_set_u32(h,  "faAnomalyCnt",  faAnomalyCount);                                 prev_faAnomalyCount = faAnomalyCount;                                chg = true; }
  // Sea state minute counters (NVS save).
  if (prev_imu_min_moving_gentle != imu_min_moving_gentle)                  { nvs_set_u32(h,  "IMU_MinMvGnt",  imu_min_moving_gentle);                          prev_imu_min_moving_gentle = imu_min_moving_gentle;                  chg = true; }
  if (prev_imu_min_moving_moderate != imu_min_moving_moderate)              { nvs_set_u32(h,  "IMU_MinMvMod",  imu_min_moving_moderate);                        prev_imu_min_moving_moderate = imu_min_moving_moderate;              chg = true; }
  if (prev_imu_min_moving_rough != imu_min_moving_rough)                    { nvs_set_u32(h,  "IMU_MinMvRgh",  imu_min_moving_rough);                           prev_imu_min_moving_rough = imu_min_moving_rough;                    chg = true; }
  if (prev_imu_min_moving_extreme != imu_min_moving_extreme)                { nvs_set_u32(h,  "IMU_MinMvExt",  imu_min_moving_extreme);                         prev_imu_min_moving_extreme = imu_min_moving_extreme;                chg = true; }
  if (prev_imu_min_stat_gentle != imu_min_stat_gentle)                      { nvs_set_u32(h,  "IMU_MinStGnt",  imu_min_stat_gentle);                            prev_imu_min_stat_gentle = imu_min_stat_gentle;                      chg = true; }
  if (prev_imu_min_stat_moderate != imu_min_stat_moderate)                  { nvs_set_u32(h,  "IMU_MinStMod",  imu_min_stat_moderate);                          prev_imu_min_stat_moderate = imu_min_stat_moderate;                  chg = true; }
  if (prev_imu_min_stat_rough != imu_min_stat_rough)                        { nvs_set_u32(h,  "IMU_MinStRgh",  imu_min_stat_rough);                             prev_imu_min_stat_rough = imu_min_stat_rough;                        chg = true; }
  if (prev_imu_min_stat_extreme != imu_min_stat_extreme)                    { nvs_set_u32(h,  "IMU_MinStExt",  imu_min_stat_extreme);                           prev_imu_min_stat_extreme = imu_min_stat_extreme;                    chg = true; }
  putBlob("IMU_HeelMax",  imu_heel_max_lifetime,             prev_imu_heel_max_lifetime);
  putBlob("IMU_PitchMax", imu_pitch_max_lifetime,            prev_imu_pitch_max_lifetime);
  putBlob("IMU_SlamMax",  imu_slam_peak_lifetime,            prev_imu_slam_peak_lifetime);
  // imuMountOrientation / CAPSIZE_THRESHOLD_DEG / PITCHPOLE_THRESHOLD_DEG / SLAM_THRESHOLD_G
  // persist via LittleFS/settings (Pattern B) — user-set form inputs, not written here.

  // Watermarks (session + lifetime peaks)
  putBlob("MaxSpd",       MaxSpeed,                          prev_MaxSpeed);
  putBlob("MaxSpd_AT",    MaxSpeed_AllTime,                  prev_MaxSpeed_AllTime);
  // Longest single trip — distances stored ×100 for 0.01-nm resolution. Epoch is Unix seconds (0 = was unsynced).
  if (prev_LongestTrip_AT != (int32_t)(LongestSingleTrip_Nm_AllTime * 100)) { nvs_set_i32(h, "LongTrip_AT",    (int32_t)(LongestSingleTrip_Nm_AllTime * 100));  prev_LongestTrip_AT = (int32_t)(LongestSingleTrip_Nm_AllTime * 100); chg = true; }
  if (prev_CurrTripDist  != (int32_t)(currentTripDistanceNm * 100))         { nvs_set_i32(h, "CurrTripDist",   (int32_t)(currentTripDistanceNm * 100));         prev_CurrTripDist  = (int32_t)(currentTripDistanceNm * 100);         chg = true; }
  if (prev_CurrTripEpoch != currentTripLastUpdateEpoch)                     { nvs_set_u32(h, "CurrTripEpch",   currentTripLastUpdateEpoch);                     prev_CurrTripEpoch = currentTripLastUpdateEpoch;                     chg = true; }
  if (prev_Max24hrDist_AT != (int32_t)(Max24hrDistance_AllTime * 100))      { nvs_set_i32(h, "Max24h_AT",      (int32_t)(Max24hrDistance_AllTime * 100));       prev_Max24hrDist_AT = (int32_t)(Max24hrDistance_AllTime * 100);      chg = true; }
  if (prev_DeepAnchor_AT != (int32_t)(DeepestAnchorage_Ft_AllTime * 10))    { nvs_set_i32(h, "DeepAnchor_AT",  (int32_t)(DeepestAnchorage_Ft_AllTime * 10));    prev_DeepAnchor_AT = (int32_t)(DeepestAnchorage_Ft_AllTime * 10);    chg = true; }
  if (prev_BestUpVMG_AT != (int32_t)(best_upwind_vmg_alltime * 100))           { nvs_set_i32(h, "BestUpVMG_AT",   (int32_t)(best_upwind_vmg_alltime * 100));           prev_BestUpVMG_AT = (int32_t)(best_upwind_vmg_alltime * 100);           chg = true; }
  if (prev_GaleHrs_AT != (int32_t)(longest_gale_duration_hours_alltime * 100)) { nvs_set_i32(h, "GaleHrs_AT",     (int32_t)(longest_gale_duration_hours_alltime * 100)); prev_GaleHrs_AT = (int32_t)(longest_gale_duration_hours_alltime * 100); chg = true; }
  // Ripple analyzer worsts — persisted so they survive reboot; cleared only by the ripple panel reset
  if (prev_faSesPkpk   != (int32_t)(faSesPkpkWorstA * 100))                    { nvs_set_i32(h, "faSesPkpk",     (int32_t)(faSesPkpkWorstA * 100));                    prev_faSesPkpk   = (int32_t)(faSesPkpkWorstA * 100);                  chg = true; }
  if (prev_faSesPeakA  != (int32_t)(faSesPeakWorstA * 100))                    { nvs_set_i32(h, "faSesPeakA",    (int32_t)(faSesPeakWorstA * 100));                    prev_faSesPeakA  = (int32_t)(faSesPeakWorstA * 100);                  chg = true; }
  if (prev_faSesPeakHz != (int32_t)(faSesPeakWorstHz * 10))                    { nvs_set_i32(h, "faSesPeakHz",   (int32_t)(faSesPeakWorstHz * 10));                    prev_faSesPeakHz = (int32_t)(faSesPeakWorstHz * 10);                  chg = true; }
  // Highest Tone in Map headline — already pre-scaled (amp pk-pk ×100, freq ×10, rpm raw); cleared by Reset Worsts / Clear Map
  if (prev_faDomAmp    != (int32_t)faDomAmpAX100)                              { nvs_set_i32(h, "faDomAmp",      (int32_t)faDomAmpAX100);                              prev_faDomAmp    = (int32_t)faDomAmpAX100;                            chg = true; }
  if (prev_faDomFreq   != (int32_t)faDomFreqHzX10)                             { nvs_set_i32(h, "faDomFreq",     (int32_t)faDomFreqHzX10);                             prev_faDomFreq   = (int32_t)faDomFreqHzX10;                           chg = true; }
  if (prev_faDomRpm    != (int32_t)faDomRpm)                                   { nvs_set_i32(h, "faDomRpm",      (int32_t)faDomRpm);                                   prev_faDomRpm    = (int32_t)faDomRpm;                                 chg = true; }
  // Operating-point context for the two headline worsts (amps ×10, temp ×10 [INT32_MIN if no probe], rpm raw, epoch raw)
  if (prev_faDomAmps   != (int32_t)(faDomAmpsA * 10))                          { nvs_set_i32(h, "faDomAmps",     (int32_t)(faDomAmpsA * 10));                          prev_faDomAmps   = (int32_t)(faDomAmpsA * 10);                        chg = true; }
  if (prev_faDomTmp    != (isnan(faDomTempF) ? INT32_MIN : (int32_t)(faDomTempF * 10)))      { nvs_set_i32(h, "faDomTmp",      (isnan(faDomTempF) ? INT32_MIN : (int32_t)(faDomTempF * 10)));      prev_faDomTmp    = (isnan(faDomTempF) ? INT32_MIN : (int32_t)(faDomTempF * 10));      chg = true; }
  if (prev_faDomEp     != (int32_t)faDomEpoch)                                 { nvs_set_i32(h, "faDomEp",       (int32_t)faDomEpoch);                                 prev_faDomEp     = (int32_t)faDomEpoch;                               chg = true; }
  if (prev_faSPkAmp    != (int32_t)(faSesPkpkAmpsA * 10))                       { nvs_set_i32(h, "faSPkAmp",      (int32_t)(faSesPkpkAmpsA * 10));                       prev_faSPkAmp    = (int32_t)(faSesPkpkAmpsA * 10);                     chg = true; }
  if (prev_faSPkTmp    != (isnan(faSesPkpkTempF) ? INT32_MIN : (int32_t)(faSesPkpkTempF * 10))) { nvs_set_i32(h, "faSPkTmp",      (isnan(faSesPkpkTempF) ? INT32_MIN : (int32_t)(faSesPkpkTempF * 10))); prev_faSPkTmp    = (isnan(faSesPkpkTempF) ? INT32_MIN : (int32_t)(faSesPkpkTempF * 10)); chg = true; }
  if (prev_faSPkRpm    != (int32_t)faSesPkpkRpm)                               { nvs_set_i32(h, "faSPkRpm",      (int32_t)faSesPkpkRpm);                               prev_faSPkRpm    = (int32_t)faSesPkpkRpm;                             chg = true; }
  if (prev_faSPkEp     != (int32_t)faSesPkpkEpoch)                             { nvs_set_i32(h, "faSPkEp",       (int32_t)faSesPkpkEpoch);                             prev_faSPkEp     = (int32_t)faSesPkpkEpoch;                           chg = true; }
  putBlob("MAmpsMax",     MeasuredAmpsMax,                   prev_MeasAmpsMax);
  putBlob("MAmpsMax_AT",  MeasuredAmpsMax_AllTime,           prev_MeasAmpsMax_AllTime);
  putBlob("RPMMax",       RPMMax,                            prev_RPMMax);
  putBlob("RPMMax_AT",    RPMMax_AllTime,                    prev_RPMMax_AllTime);
  putBlob("IBVMax",       IBVMax,                            prev_IBVMax);
  putBlob("PeakV_AT",     PeakVoltage_AllTime,               prev_PeakV_AllTime);
  putBlob("MinV",         MinVoltage,                        prev_MinVoltage);
  putBlob("MinV_AT",      MinVoltage_AllTime,                prev_MinVoltage_AllTime);
  putBlob("BdTmpMaxAt",   board_temp_max_alltime,            prev_board_temp_max);
  putBlob("BdTmpMinAt",   board_temp_min_alltime,            prev_board_temp_min);
  putBlob("BaroMaxAt",    baro_pressure_max_alltime,         prev_baro_max);
  putBlob("BaroMinAt",    baro_pressure_min_alltime,         prev_baro_min);
  putBlob("MaxTherm",     MaxTemperatureThermistor,          prev_MaxTempTherm);
  putBlob("MaxTherm_AT",  MaxTemperatureThermistor_AllTime,  prev_MaxTempTherm_AllTime);
  putBlob("MaxAltTempF",  MaxAlternatorTemperatureF,         prev_MaxAltTempF);
  putBlob("MAltTempF_AT", MaxAlternatorTemperatureF_AllTime, prev_MaxAltTempF_AllTime);
  putBlob("MaxWApp_AT",   max_wind_speed_apparent_alltime,   prev_MaxWindApp);
  putBlob("MaxWTr_AT",    max_wind_speed_true_alltime,       prev_MaxWindTrue);
  putBlob("UVToday",      UVToday,                           prev_UVToday);
  putBlob("UVTomorrow",   UVTomorrow,                        prev_UVTomorrow);
  putBlob("UVDay2",       UVDay2,                            prev_UVDay2);

  // Barometric pressure 7-day history — 2 KB blob + head index + last-sample epoch.
  // Only written when the ring head moved since last save (a new sample landed). Written from a PSRAM copy (see putBlob),
  // taken again if the loop's sampler moved the head during it. No PSRAM for the copy: skipped, still due at the next save.
  if (baroPressureHistory && prev_baroHistoryHead != baroHistoryHead) {
    uint16_t *ring = (uint16_t *)ps_malloc(BARO_HISTORY_SIZE * sizeof(uint16_t));
    if (ring) {
      uint16_t head;
      time_t epoch;
      bool real;
      do {
        head = baroHistoryHead;
        memcpy(ring, baroPressureHistory, BARO_HISTORY_SIZE * sizeof(uint16_t));
        epoch = baroGapNvsEpoch ? (time_t)baroGapNvsEpoch : baroHistoryLastEpoch;   // a marked boot gap: served 0, stored here (baroMarkBootGap)
        real = baroEpochReal;
      } while (head != baroHistoryHead);
      nvs_set_blob(h, "BaroHist",     ring, BARO_HISTORY_SIZE * sizeof(uint16_t));
      nvs_set_u16(h,  "BaroHistHead", head);
      // Bit 0 = stamped by a real clock: the next cold boot may then measure the off time exactly (baroGapService).
      nvs_set_u32(h,  "BaroHistEpch", epoch ? (((uint32_t)epoch & ~1UL) | (real ? 1UL : 0UL)) : 0);
      free(ring);
      prev_baroHistoryHead = head;
      chg = true;
    }
  }

  // Bus-off record (§16.9): only after n2kBusTick changed it, from a PSRAM copy taken between its writes.
  if (n2kBo && n2kBoSeq != prev_n2kBoSeq) {
    N2kBusOffStore *cp = (N2kBusOffStore *)ps_malloc(sizeof(N2kBusOffStore));
    if (cp) {
      uint32_t q = 0;
      bool got = false;
      for (uint8_t tries = 0; tries < 4 && !got; tries++) {
        q = n2kBoSeq;
        if (q & 1) continue;
        __sync_synchronize();
        memcpy(cp, n2kBo, sizeof(N2kBusOffStore));
        __sync_synchronize();
        got = (n2kBoSeq == q);
      }
      if (got) {
        nvs_set_blob(h, "n2kBoff", cp, sizeof(N2kBusOffStore));
        prev_n2kBoSeq = q;
        chg = true;
      }
      free(cp);
    }
  }

  // Soft clock anchor: lets a cold power-up seed a timebase before any live source (restoreSoftClock step 2).
  // No periodic commits: the field-off/shutdown cadence keeps flash wear low.
  if (timeIsSynced && timeBase > 0) {
    nvs_set_u32(h, "SoftClockEp", (uint32_t)getCurrentTimestamp());
    chg = true;
  }
  // Every observed tick changes it. Shutdown, field-off drain and planned-reboot saves always write it; the boot save waits
  // (g_batWearHourlyOnly), since a soft reset keeps the RTC copy anyway.
  if ((!g_batWearHourlyOnly || g_batWearSaveReq || (uint32_t)(millis() - g_batWearLastSaveMs) >= 3600000UL) && batteryWearSaveTo(h)) chg = true;

  if (chg) nvsNote(nvs_commit(h));
  nvs_close(h);
  overheatSafeTimeFlush();
  lastNVSSaveTime = millis();
  uint32_t _nvsElapsed = lastNVSSaveTime - _nvsT0;
  nvsFullSaveLastMs = (_nvsElapsed > 65535UL) ? 65535 : (uint16_t)_nvsElapsed;
  if (nvsFullSaveLastMs > nvsFullSaveWorstMs) nvsFullSaveWorstMs = nvsFullSaveLastMs;
  nvsFullSaveCount++;
}
#undef nvs_set_blob
#undef nvs_set_i32
#undef nvs_set_u16
#undef nvs_set_u32
#undef nvs_set_u64

// The four lifetime energy counters alone, written with the solar ledger's live-day blob (sledWrite) so a power cut at
// anchor brings them back no older than that blob's baselines. Callers hold the field cut; u32 items need no copy.
// Shares saveNVSDataFull's prev_ shadows: each key is written only when it moved, and its shadow takes the value written.
void saveEnergyCountersNvs() {
  if (importRebootPending) return;   // a records import just wrote these keys; the reboot loads them
  if (hardwarePresent != 1 || demoSeal) return;
  const uint32_t c = (uint32_t)ChargedEnergy_AllTime, d = (uint32_t)DischargedEnergy_AllTime;
  const uint32_t a = (uint32_t)AlternatorChargedEnergy_AllTime, s = (uint32_t)SolarChargedEnergy_AllTime;
  if (c == prev_ChargedEnergy_AllTime && d == prev_DischrgdEnergy_AllTime
      && a == prev_AltChrgdEnergy_AllTime && s == prev_SolarEnergy_AllTime) return;
  nvs_handle_t h;
  if (nvs_open("storage", NVS_READWRITE, &h) != ESP_OK) return;
  if (c != prev_ChargedEnergy_AllTime)  { nvs_set_u32(h, "ChrgdEng_AT", c);   prev_ChargedEnergy_AllTime = c; }
  if (d != prev_DischrgdEnergy_AllTime) { nvs_set_u32(h, "DschrgEng_AT", d);  prev_DischrgdEnergy_AllTime = d; }
  if (a != prev_AltChrgdEnergy_AllTime) { nvs_set_u32(h, "AltChrgEng_AT", a); prev_AltChrgdEnergy_AllTime = a; }
  if (s != prev_SolarEnergy_AllTime)    { nvs_set_u32(h, "SolarEng_AT", s);   prev_SolarEnergy_AllTime = s; }
  nvs_commit(h);
  nvs_close(h);
}


// Hardware gate for flash work on the loop: the field gate physically cut. Not fieldActiveStatus, which reads 0 during
// a live duty-0 CV hold with GPIO4 up (flash writes there stalled the control loop). Anything touching LittleFS from
// loop() gates on THIS. 20 s = 2x the fast-OV lockout cap (nextFastOvLockoutMs, 10 s) so OV churn, crank dips and the
// LM2907 ~4.6 s false-zero never reach flash; grow it with that cap. Longer lockouts may flush: deliberate (field dead).
bool fieldCutSettled(uint32_t extraMs) {
  static unsigned long fieldCutAt = 0;
  if (!gpio4IsLow) {
    fieldCutAt = 0;
    return false;
  }
  if (fieldCutAt == 0) {
    fieldCutAt = millis();
    return false;
  }
  return (millis() - fieldCutAt >= 20000UL + extraMs);
}

// Do not add a periodic NVS save: nvs_commit() blocks Core 1 for hundreds of ms during sector erase. All NVS
// persistence goes through saveNVSDataFull() at the field-off edge and at shutdown, both with the field off.
// One exception: the battery wear blob also saves hourly while the field stays cut (loop(), batteryWearSaveNow()).

// First-boot SoC seed, run at the end of setup() so IBV and the vessel-info values are real (defaults at loadNVSData).
// With Vessel Info never saved it waits: saveVesselInfoToNvs() re-invokes it, so it never runs on compile-time defaults.
// SOC holds a provisional 50 % meanwhile, never persisted (saveNVSDataFull guard), so the deferral survives reboots.
void seedSocFromVoltage() {
  if (!socSeedPending) return;
  if (!vesselInfoSaved) return;
  socSeedPending = false;

  float voltage = 0.0f;
  alarmBatteryVoltage(voltage);   // the alarms' source: an owner-ignored or stale reading seeds nothing
  float socM = SYSTEM_VOLTAGE_CLASS / 12.0f;  // bank-class scale for the 12V-referenced thresholds
  int estimatedSoC = 50;                 // fallback if the INA never produced a sane reading

  // Hoisted so the /socseed snapshot below can record them; snapVlo/plo..vhi/phi are the
  // OCV-table bracket (or lead-acid ladder rung) the lookup actually landed in.
  float iBat = 0.0f, battSeedTempF = NAN, rTempScale = 1.0f, vOcv = 0.0f;
  uint8_t battSeedTempSrc = 0;         // batteryTempF() source behind battSeedTempF, stamped into the snapshot
  float snapVlo = 0.0f, snapVhi = 0.0f;
  int snapPlo = 0, snapPhi = 0;
  bool isLithium = false;

  if (voltage > 5.0f) {  // same sanity floor as the INA read path
    isLithium = batteryIsLithium();

    // Back out OCV before the lookup (Vocv ≈ Vterm − I·Reff): one Reff per chemistry replaces the C-rate curve families.
    // Reff per 100 Ah 12 V block incl. polarization: LFP ~6 mΩ, lead-acid ~12 mΩ; parallel Ah divides, series multiplies;
    // clamped against a bogus current. Reff ~doubles per −20 °C, scaled only by a measured battery temperature (never the
    // board's); none at boot leaves the scale at 1.00, uncorrected.
    battSeedTempF = batteryTempF(&battSeedTempSrc);
    if (isfinite(battSeedTempF)) {
      float tC = (battSeedTempF - 32.0f) / 1.8f;
      rTempScale = constrain(expf(0.035f * (25.0f - tC)), 0.5f, 3.0f);
    }

    iBat = getBatteryCurrent();  // positive = charging
    float corr = 0.0f;
    if (BatteryCapacity_Ah > 0) {
      float r100 = (isLithium ? 0.006f : 0.012f) * rTempScale;
      corr = iBat * r100 * (100.0f / (float)BatteryCapacity_Ah) * socM;
      corr = constrain(corr, -0.6f * socM, 0.6f * socM);
    }
    vOcv = voltage - corr;

    // One lookup for every chemistry: capOcvVolt[] is chemistry-matched at commissioning
    // (applyChemistryOcvPreset) and honors a hand-tuned curve. ocvToSoC scales by SYSTEM_VOLTAGE_CLASS/12.
    estimatedSoC = (int)(ocvToSoC(vOcv) + 0.5f);
    if (vOcv >= capOcvVolt[0] * socM) {
      snapVlo = snapVhi = capOcvVolt[0] * socM;
      snapPlo = snapPhi = capOcvSocPct[0];
    } else if (vOcv < capOcvVolt[CAP_OCV_ROWS - 1] * socM) {
      snapVlo = snapVhi = capOcvVolt[CAP_OCV_ROWS - 1] * socM;
      snapPlo = snapPhi = capOcvSocPct[CAP_OCV_ROWS - 1];
    } else {
      for (int i = 0; i < CAP_OCV_ROWS - 1; i++) {
        float vHi = capOcvVolt[i] * socM, vLo = capOcvVolt[i + 1] * socM;
        if (vOcv <= vHi && vOcv >= vLo) {
          snapVhi = vHi; snapPhi = capOcvSocPct[i];
          snapVlo = vLo; snapPlo = capOcvSocPct[i + 1];
          break;
        }
      }
    }
    char tseed[32];
    if (isfinite(battSeedTempF)) snprintf(tseed, sizeof(tseed), "%.0f°F %s", battSeedTempF, battTempSrcName(battSeedTempSrc));
    else                         strcpy(tseed, "no batt temp");
    Serial.printf("SOC SEED: estimated %d%% from %.2fV terminal, %.1fA, %s (Rx%.2f) -> %.2fV OCV (%s curve, %s Reff)\n",
                  estimatedSoC, voltage, iBat, tseed, rTempScale,
                  vOcv, BATTERY_TYPE, isLithium ? "Li" : "Pb");
  } else {
    Serial.printf("SOC SEED: no valid voltage (%.2fV) - defaulting to 50%%\n", voltage);
  }

  SOC_percent = estimatedSoC * 100;
  if (coulombSeedPending) {
    // UpdateBatterySOC re-derives SOC_percent from the coulomb count every tick, so this
    // is the assignment that actually sticks.
    CoulombCount_Ah_scaled = (BatteryCapacity_Ah * SOC_percent) / 100;
    coulombSeedPending = false;
  }

  // One-shot record served by /socseed for the commissioning popup; ack cleared so it auto-shows once
  String snap = String("{\"fb\":") + ((voltage > 5.0f) ? "0" : "1")
              + ",\"v\":" + String(voltage, 3)
              + ",\"i\":" + String(iBat, 2)
              + ",\"tF\":" + (isnan(battSeedTempF) ? String("null") : String(battSeedTempF, 1))
              + ",\"tsrc\":" + String((int)battSeedTempSrc)
              + ",\"rs\":" + String(rTempScale, 3)
              + ",\"cap\":" + String(BatteryCapacity_Ah)
              + ",\"sysV\":" + String((int)SYSTEM_VOLTAGE_CLASS)
              + ",\"lith\":" + (isLithium ? "1" : "0")
              + ",\"chem\":\"" + String(BATTERY_TYPE) + "\""
              + ",\"vocv\":" + String(vOcv, 3)
              + ",\"vlo\":" + String(snapVlo, 3) + ",\"plo\":" + String(snapPlo)
              + ",\"vhi\":" + String(snapVhi, 3) + ",\"phi\":" + String(snapPhi)
              + ",\"soc\":" + String(estimatedSoC) + "}";
  settingWrite(NK_SocSeedSnap, snap.c_str());
  settingWrite(NK_SocSeedAck, "0");
}

// A boot that carries a persisted SoC forward runs no new estimate, so a leftover un-acked
// commissioning snapshot would re-open the popup on every reboot/OTA. Only ever flips 0 -> 1.
void socSeedAutoAck() {
  if (settingExists(NK_SocSeedAck) && settingRead(NK_SocSeedAck) != "1") settingWrite(NK_SocSeedAck, "1");
}

void loadNVSData() {
  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open("storage", NVS_READONLY, &nvs_handle);
  if (err != ESP_OK) {
    queueConsoleMessage("NVS: No existing data found, using defaults");
    Serial.println("NVS: No existing data found, using defaults");
    // No namespace (fresh/wiped NVS) = the NOT FOUND case below: seed, or the count keeps its 75 Ah default.
    socSeedPending = true;
    coulombSeedPending = true;
    return;
  }

  size_t required_size;
  uint32_t temp_uint32;
  int32_t temp_int32;

  // Session Energy Tracking
  if (nvs_get_u32(nvs_handle, "ChargedEnergy", &temp_uint32) == ESP_OK) ChargedEnergy = temp_uint32;
  if (nvs_get_u32(nvs_handle, "DischrgdEnergy", &temp_uint32) == ESP_OK) DischargedEnergy = temp_uint32;
  if (nvs_get_u32(nvs_handle, "AltChrgdEnergy", &temp_uint32) == ESP_OK) AlternatorChargedEnergy = temp_uint32;
  if (nvs_get_u32(nvs_handle, "SolarEnergy", &temp_uint32) == ESP_OK) SolarChargedEnergy = temp_uint32;
  if (nvs_get_i32(nvs_handle, "AltFuelUsed", &temp_int32) == ESP_OK) AlternatorFuelUsed = temp_int32 / 10.0f;
  if (nvs_get_i32(nvs_handle, "EngineFuel", &temp_int32) == ESP_OK) EngineFuelUsed = temp_int32 / 10.0f;

  if (nvs_get_u32(nvs_handle, "ChrgdEng_AT", &temp_uint32) == ESP_OK) ChargedEnergy_AllTime = temp_uint32;
  if (nvs_get_u32(nvs_handle, "DschrgEng_AT", &temp_uint32) == ESP_OK) DischargedEnergy_AllTime = temp_uint32;
  if (nvs_get_u32(nvs_handle, "AltChrgEng_AT", &temp_uint32) == ESP_OK) AlternatorChargedEnergy_AllTime = temp_uint32;
  if (nvs_get_u32(nvs_handle, "SolarEng_AT", &temp_uint32) == ESP_OK) SolarChargedEnergy_AllTime = temp_uint32;
  if (nvs_get_i32(nvs_handle, "AltFuel_AT", &temp_int32) == ESP_OK) AlternatorFuelUsed_AllTime = temp_int32 / 10.0;
  if (nvs_get_i32(nvs_handle, "EngFuel_AT", &temp_int32) == ESP_OK) EngineFuelUsed_AllTime = temp_int32 / 10.0;

  // Session Runtime Tracking
  if (nvs_get_i32(nvs_handle, "EngineRunTime", &temp_int32) == ESP_OK) EngineRunTime = temp_int32;
  if (nvs_get_i32(nvs_handle, "EngineCycles", &temp_int32) == ESP_OK) EngineCycles = temp_int32;
  if (nvs_get_i32(nvs_handle, "AltOnTime", &temp_int32) == ESP_OK) AlternatorOnTime = temp_int32;

  if (nvs_get_i32(nvs_handle, "EngRunTime_AT", &temp_int32) == ESP_OK) EngineRunTime_AllTime = temp_int32;
  if (nvs_get_i32(nvs_handle, "PerfSailSec", &temp_int32) == ESP_OK) perfSailSeconds = temp_int32;
  if (nvs_get_i32(nvs_handle, "PerfMotorSec", &temp_int32) == ESP_OK) perfMotorSeconds = temp_int32;
  if (nvs_get_i32(nvs_handle, "EngCycles_AT", &temp_int32) == ESP_OK) EngineCycles_AllTime = temp_int32;
  if (nvs_get_i32(nvs_handle, "AltOnTime_AT", &temp_int32) == ESP_OK) AlternatorOnTime_AllTime = temp_int32;
  if (nvs_get_u32(nvs_handle, "FieldHeatLimS", &temp_uint32) == ESP_OK) g_fieldHeatLimS = temp_uint32;
  if (nvs_get_u32(nvs_handle, "FieldCurLimS", &temp_uint32) == ESP_OK) g_fieldCurLimS = temp_uint32;
  if (nvs_get_u32(nvs_handle, "FieldHeatLimSes", &temp_uint32) == ESP_OK) g_fieldHeatLimSesS = temp_uint32;
  if (nvs_get_u32(nvs_handle, "FieldCurLimSes", &temp_uint32) == ESP_OK) g_fieldCurLimSesS = temp_uint32;

  if (nvs_get_u32(nvs_handle, "ChrgCycEnergy", &temp_uint32) == ESP_OK) ChargeCycleEnergy = temp_uint32;

  if (nvs_get_i32(nvs_handle, "ChrgCyc_AT", &temp_int32) == ESP_OK) ChargeCycles_AllTime = temp_int32;

  // App-usage lifetime totals
  if (nvs_get_i32(nvs_handle, "UsgTime_AT", &temp_int32) == ESP_OK) UsageOpenTime_AllTime = temp_int32;
  if (nvs_get_i32(nvs_handle, "UsgOpens_AT", &temp_int32) == ESP_OK) UsageOpens_AllTime = temp_int32;
  if (nvs_get_i32(nvs_handle, "UsgDays_AT", &temp_int32) == ESP_OK) UsageDays_AllTime = temp_int32;

  // Session Travel Statistics
  if (nvs_get_i32(nvs_handle, "TotalDist100", &temp_int32) == ESP_OK) TotalDistance = temp_int32 / 100.0f;
  if (nvs_get_i32(nvs_handle, "AvgSpeed", &temp_int32) == ESP_OK) AvgSpeed = temp_int32 / 100.0f;
  required_size = sizeof(double);
  nvs_get_blob(nvs_handle, "SpdAccum", &speedAccumulator, &required_size);
  if (nvs_get_u32(nvs_handle, "SpdTime", &temp_uint32) == ESP_OK) totalSpeedSampleTime = temp_uint32;

  if (nvs_get_i32(nvs_handle, "TotDist100_AT", &temp_int32) == ESP_OK) TotalDistance_AllTime = temp_int32 / 100.0f;
  if (nvs_get_i32(nvs_handle, "AvgSpd_AT", &temp_int32) == ESP_OK) AvgSpeed_AllTime = temp_int32 / 100.0f;

  // Longest single trip (lifetime + in-progress recovery). Boot recovery resolves once time syncs (see Step 4 hook).
  if (nvs_get_i32(nvs_handle, "LongTrip_AT", &temp_int32) == ESP_OK) LongestSingleTrip_Nm_AllTime = temp_int32 / 100.0f;
  if (nvs_get_i32(nvs_handle, "CurrTripDist", &temp_int32) == ESP_OK) currentTripDistanceNm = temp_int32 / 100.0f;
  if (nvs_get_u32(nvs_handle, "CurrTripEpch", &temp_uint32) == ESP_OK) currentTripLastUpdateEpoch = temp_uint32;
  if (currentTripDistanceNm > 0.0f || currentTripLastUpdateEpoch > 0) tripPendingRecovery = true;
  if (nvs_get_i32(nvs_handle, "Max24h_AT", &temp_int32) == ESP_OK) Max24hrDistance_AllTime = temp_int32 / 100.0f;
  if (nvs_get_i32(nvs_handle, "DeepAnchor_AT", &temp_int32) == ESP_OK) DeepestAnchorage_Ft_AllTime = temp_int32 / 10.0f;
  if (nvs_get_i32(nvs_handle, "BestUpVMG_AT", &temp_int32) == ESP_OK) best_upwind_vmg_alltime = temp_int32 / 100.0f;
  if (nvs_get_i32(nvs_handle, "GaleHrs_AT", &temp_int32) == ESP_OK) longest_gale_duration_hours_alltime = temp_int32 / 100.0f;
  if (nvs_get_i32(nvs_handle, "faSesPkpk", &temp_int32) == ESP_OK) faSesPkpkWorstA = temp_int32 / 100.0f;
  if (nvs_get_i32(nvs_handle, "faSesPeakA", &temp_int32) == ESP_OK) faSesPeakWorstA = temp_int32 / 100.0f;
  if (nvs_get_i32(nvs_handle, "faSesPeakHz", &temp_int32) == ESP_OK) faSesPeakWorstHz = temp_int32 / 10.0f;
  if (nvs_get_i32(nvs_handle, "faDomAmp", &temp_int32) == ESP_OK) faDomAmpAX100 = (uint16_t)temp_int32;     // Highest Tone in Map: pre-scaled, store/restore raw
  if (nvs_get_i32(nvs_handle, "faDomFreq", &temp_int32) == ESP_OK) faDomFreqHzX10 = (uint16_t)temp_int32;
  if (nvs_get_i32(nvs_handle, "faDomRpm", &temp_int32) == ESP_OK) faDomRpm = (uint16_t)temp_int32;
  // Operating-point context (temp sentinel INT32_MIN -> NAN, "no probe at capture")
  if (nvs_get_i32(nvs_handle, "faDomAmps", &temp_int32) == ESP_OK) faDomAmpsA = temp_int32 / 10.0f;
  if (nvs_get_i32(nvs_handle, "faDomTmp", &temp_int32) == ESP_OK) faDomTempF = (temp_int32 == INT32_MIN) ? NAN : temp_int32 / 10.0f;
  if (nvs_get_i32(nvs_handle, "faDomEp", &temp_int32) == ESP_OK) faDomEpoch = (uint32_t)temp_int32;
  if (nvs_get_i32(nvs_handle, "faSPkAmp", &temp_int32) == ESP_OK) faSesPkpkAmpsA = temp_int32 / 10.0f;
  if (nvs_get_i32(nvs_handle, "faSPkTmp", &temp_int32) == ESP_OK) faSesPkpkTempF = (temp_int32 == INT32_MIN) ? NAN : temp_int32 / 10.0f;
  if (nvs_get_i32(nvs_handle, "faSPkRpm", &temp_int32) == ESP_OK) faSesPkpkRpm = (uint16_t)temp_int32;
  if (nvs_get_i32(nvs_handle, "faSPkEp", &temp_int32) == ESP_OK) faSesPkpkEpoch = (uint32_t)temp_int32;

  // Speed AllTime accumulators (restore so AvgSpeed_AllTime continues correctly after reboot)
  required_size = sizeof(double);
  nvs_get_blob(nvs_handle, "SpdAccum_AT", &speedAccumulator_AllTime, &required_size);
  if (nvs_get_u32(nvs_handle, "SpdTime_AT", &temp_uint32) == ESP_OK) totalSpeedSampleTime_AllTime = temp_uint32;
  if (totalSpeedSampleTime_AllTime > 0)
    AvgSpeed_AllTime = speedAccumulator_AllTime / totalSpeedSampleTime_AllTime;

  // Sailing metrics
  required_size = sizeof(float);
  nvs_get_blob(nvs_handle, "SailDays_AT", &sailing_days_alltime, &required_size);
  required_size = sizeof(float);
  nvs_get_blob(nvs_handle, "SailDist_AT", &sailing_dist_alltime, &required_size);
  required_size = sizeof(float);
  nvs_get_blob(nvs_handle, "AltPwrMax_AT", &alt_power_max_alltime_w, &required_size);
  required_size = sizeof(float);
  nvs_get_blob(nvs_handle, "SolPwrMax_AT", &solar_power_max_alltime_w, &required_size);


  // Average SOC (Session)
  if (nvs_get_i32(nvs_handle, "AvgSOC", &temp_int32) == ESP_OK) AvgSOC = temp_int32 / 100.0f;

  // Average SOC (AllTime - load ACCUMULATORS, then calculate average)
  uint64_t temp_uint64;
  if (nvs_get_u64(nvs_handle, "SocAccum_AT", &temp_uint64) == ESP_OK) {
    socAccumulator_AllTime = temp_uint64 / 100.0;
    Serial.printf("NVS LOAD: socAccumulator_AllTime = %.2f\n", socAccumulator_AllTime);
  }

  if (nvs_get_u32(nvs_handle, "SocTime_AT", &temp_uint32) == ESP_OK) {
    totalSocSampleTime_AllTime = temp_uint32;
    Serial.printf("NVS LOAD: totalSocSampleTime_AllTime = %lu sec (%.1f hours)\n",
                  temp_uint32, temp_uint32 / 3600.0f);
  }

  // Voltage AllTime accumulators (restore so AvgVoltage_AllTime continues correctly after reboot)
  required_size = sizeof(double);
  nvs_get_blob(nvs_handle, "VltAccum_AT", &voltageAccumulator_AllTime, &required_size);
  if (nvs_get_u32(nvs_handle, "VltTime_AT", &temp_uint32) == ESP_OK) totalVoltageSampleTime_AllTime = temp_uint32;
  if (nvs_get_u32(nvs_handle, "PwrTime_AT", &temp_uint32) == ESP_OK) totalPoweredTime_AllTime = temp_uint32;
  { uint64_t v; if (nvs_get_u64(nvs_handle, "OvhtSinceMs", &v) == ESP_OK) timeSinceLastOverheat = v; }
  if (totalVoltageSampleTime_AllTime > 0)
    AvgVoltage_AllTime = voltageAccumulator_AllTime / totalVoltageSampleTime_AllTime;

  if (totalSocSampleTime_AllTime > 0) {
    AvgSOC_AllTime = socAccumulator_AllTime / totalSocSampleTime_AllTime;
    Serial.printf("NVS LOAD: Calculated AvgSOC_AllTime = %.2f%%\n", AvgSOC_AllTime);
  } else {
    Serial.println("NVS LOAD: No AllTime SOC history found");
  }

  // Battery State (with initialization if not found)
  if (nvs_get_i32(nvs_handle, "SOC_percent", &temp_int32) == ESP_OK) {
    SOC_percent = temp_int32;
    Serial.printf("NVS LOAD: SOC_percent = %d (%.2f%%)\n", temp_int32, temp_int32 / 100.0f);
  } else {
    // No saved SoC: IBV is still 0 (first INA228 read is at the end of setup) and vessel info isn't parsed,
    // so defer to seedSocFromVoltage(); provisional 50 % until then.
    SOC_percent = 5000;
    socSeedPending = true;
    Serial.println("NVS LOAD: SOC_percent NOT FOUND - voltage-based seed deferred to end of setup");
  }

  if (nvs_get_i32(nvs_handle, "CoulombCount", &temp_int32) == ESP_OK) {
    CoulombCount_Ah_scaled = temp_int32;
    Serial.printf("NVS LOAD: CoulombCount_Ah_scaled = %d\n", temp_int32);
  } else {
    // Provisional: with the seed deferred, seedSocFromVoltage() re-derives it from the real voltage and bank
    // capacity (BatteryCapacity_Ah is still the compile-time default here).
    CoulombCount_Ah_scaled = (BatteryCapacity_Ah * SOC_percent) / 100;
    coulombSeedPending = true;

    Serial.printf("NVS LOAD: CoulombCount NOT FOUND - initialized to %d based on SoC\n",
                  CoulombCount_Ah_scaled);
  }

  // Session Health Stats (restore to prior-session variables)
  if (nvs_get_u32(nvs_handle, "SessionDur", &temp_uint32) == ESP_OK) LastSessionDuration = temp_uint32;
  if (nvs_get_i32(nvs_handle, "MaxLoop", &temp_int32) == ESP_OK) LastSessionMaxLoopTime = temp_int32;
  if (nvs_get_i32(nvs_handle, "MinHeap", &temp_int32) == ESP_OK) lastSessionMinHeap = temp_int32;

  // System Health Counters
  if (nvs_get_i32(nvs_handle, "PowerCycles", &temp_int32) == ESP_OK) totalPowerCycles = temp_int32;

  // Thermal Stress
  required_size = sizeof(float);
  nvs_get_blob(nvs_handle, "InsulDamage", &CumulativeInsulationDamage, &required_size);
  nvs_get_blob(nvs_handle, "GreaseDamage", &CumulativeGreaseDamage, &required_size);
  nvs_get_blob(nvs_handle, "BrushDamage", &CumulativeBrushDamage, &required_size);
  deriveAltLifePercents();

  // Temp-comp zero-correction learned equation (hold-last-good survives reboot). Old AltZero/LastZeroTime/
  // LastZeroTemp keys are orphaned and intentionally not read.
  if (nvs_get_i32(nvs_handle, "ZFitValid",  &temp_int32) == ESP_OK) zfValid  = temp_int32;
  if (nvs_get_i32(nvs_handle, "ZFitSensor", &temp_int32) == ESP_OK) zfSensor = temp_int32;
  required_size = sizeof(float);
  nvs_get_blob(nvs_handle, "ZFitC",  &zfC,  &required_size);
  nvs_get_blob(nvs_handle, "ZFitB",  &zfB,  &required_size);
  nvs_get_blob(nvs_handle, "ZFitR2", &zfR2, &required_size);
  if (nvs_get_u32(nvs_handle, "ZFitEpoch", &temp_uint32) == ESP_OK) zfLastEpoch = temp_uint32;

  // IMU Lifetime Counters
  if (nvs_get_u32(nvs_handle, "IMU_Capsize", &temp_uint32) == ESP_OK) imu_capsize_count = temp_uint32;
  if (nvs_get_u32(nvs_handle, "IMU_Pitchpol", &temp_uint32) == ESP_OK) imu_pitchpole_count = temp_uint32;
  if (nvs_get_u32(nvs_handle, "IMU_SlamLife", &temp_uint32) == ESP_OK) imu_slam_count_lifetime = temp_uint32;
  if (nvs_get_u32(nvs_handle, "faAnomalyCnt", &temp_uint32) == ESP_OK) faAnomalyCount = temp_uint32;

  // Sea state minute counters (NVS load).
  if (nvs_get_u32(nvs_handle, "IMU_MinMvGnt",  &temp_uint32) == ESP_OK) imu_min_moving_gentle   = temp_uint32;
  if (nvs_get_u32(nvs_handle, "IMU_MinMvMod",  &temp_uint32) == ESP_OK) imu_min_moving_moderate = temp_uint32;
  if (nvs_get_u32(nvs_handle, "IMU_MinMvRgh",  &temp_uint32) == ESP_OK) imu_min_moving_rough    = temp_uint32;
  if (nvs_get_u32(nvs_handle, "IMU_MinMvExt",  &temp_uint32) == ESP_OK) imu_min_moving_extreme  = temp_uint32;
  if (nvs_get_u32(nvs_handle, "IMU_MinStGnt",  &temp_uint32) == ESP_OK) imu_min_stat_gentle     = temp_uint32;
  if (nvs_get_u32(nvs_handle, "IMU_MinStMod",  &temp_uint32) == ESP_OK) imu_min_stat_moderate   = temp_uint32;
  if (nvs_get_u32(nvs_handle, "IMU_MinStRgh",  &temp_uint32) == ESP_OK) imu_min_stat_rough      = temp_uint32;
  if (nvs_get_u32(nvs_handle, "IMU_MinStExt",  &temp_uint32) == ESP_OK) imu_min_stat_extreme    = temp_uint32;

  // IMU Lifetime Maximums
  required_size = sizeof(float);
  nvs_get_blob(nvs_handle, "IMU_HeelMax", &imu_heel_max_lifetime, &required_size);
  nvs_get_blob(nvs_handle, "IMU_PitchMax", &imu_pitch_max_lifetime, &required_size);
  nvs_get_blob(nvs_handle, "IMU_SlamMax", &imu_slam_peak_lifetime, &required_size);

  // imuMountOrientation and the CAPSIZE / PITCHPOLE / SLAM thresholds load in InitSystemSettings (Pattern B).

  // Extrema, environment maxima, and UV forecast
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "MaxSpd",      &MaxSpeed,                         &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "MaxSpd_AT",   &MaxSpeed_AllTime,                 &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "MAmpsMax",    &MeasuredAmpsMax,                  &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "MAmpsMax_AT", &MeasuredAmpsMax_AllTime,          &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "RPMMax",      &RPMMax,                           &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "RPMMax_AT",   &RPMMax_AllTime,                   &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "IBVMax",      &IBVMax,                           &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "PeakV_AT",    &PeakVoltage_AllTime,              &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "MinV",        &MinVoltage,                       &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "MinV_AT",     &MinVoltage_AllTime,               &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "BdTmpMaxAt",  &board_temp_max_alltime,           &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "BdTmpMinAt",  &board_temp_min_alltime,           &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "BaroMaxAt",   &baro_pressure_max_alltime,        &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "BaroMinAt",   &baro_pressure_min_alltime,        &required_size);
  // A NaN/Inf watermark from older firmware would never update again (NaN compares false).
  if (!isfinite(board_temp_max_alltime))    board_temp_max_alltime    = -999.0f;
  if (!isfinite(board_temp_min_alltime))    board_temp_min_alltime    =  999.0f;
  if (!isfinite(baro_pressure_max_alltime)) baro_pressure_max_alltime =    0.0f;
  if (!isfinite(baro_pressure_min_alltime)) baro_pressure_min_alltime = 9999.0f;
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "MaxTherm",    &MaxTemperatureThermistor,         &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "MaxTherm_AT", &MaxTemperatureThermistor_AllTime, &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "MaxAltTempF", &MaxAlternatorTemperatureF,        &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "MAltTempF_AT", &MaxAlternatorTemperatureF_AllTime, &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "MaxWApp_AT",  &max_wind_speed_apparent_alltime,  &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "MaxWTr_AT",   &max_wind_speed_true_alltime,      &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "UVToday",     &UVToday,                          &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "UVTomorrow",  &UVTomorrow,                       &required_size);
  required_size = sizeof(float); nvs_get_blob(nvs_handle, "UVDay2",      &UVDay2,                           &required_size);

  // Barometric pressure 14-day history. Buffer is ps_malloc'd in setup() before this runs; missing keys leave
  // it zeroed, which JS treats as "no sample".
  if (baroPressureHistory) {
    required_size = BARO_HISTORY_SIZE * sizeof(uint16_t);
    nvs_get_blob(nvs_handle, "BaroHist", baroPressureHistory, &required_size);
    nvs_get_u16(nvs_handle, "BaroHistHead", (uint16_t *)&baroHistoryHead);
    uint32_t epochTmp = 0;
    nvs_get_u32(nvs_handle, "BaroHistEpch", &epochTmp);
    baroHistoryLastEpoch = (time_t)(epochTmp & ~1UL);
    baroEpochReal = (epochTmp & 1UL) != 0;
    prev_baroHistoryHead = baroHistoryHead;
  }
  batteryWearLoadFrom(nvs_handle);

  // Bus-off record (§16.9): once per boot, so the demo's exit reload cannot drop bus-offs recorded since.
  static bool n2kBoLoaded = false;
  if (!n2kBoLoaded && n2kBusOffStoreReady()) {
    n2kBoLoaded = true;
    size_t sz = sizeof(N2kBusOffStore);
    if (nvs_get_blob(nvs_handle, "n2kBoff", n2kBo, &sz) != ESP_OK || sz != sizeof(N2kBusOffStore) || n2kBo->ver != N2K_BO_VER
        || n2kBo->count > N2K_BO_N || n2kBo->head >= N2K_BO_N) {
      memset(n2kBo, 0, sizeof(N2kBusOffStore));
      n2kBo->ver = N2K_BO_VER;
    }
  }

  nvs_close(nvs_handle);
  //queueConsoleMessage("NVS: Persistent data loaded successfully");
}

// ── Barometer ring across a reboot ──────────────────────────────────────────
// script.js and the GX app place ring slot k at "newest epoch - k x 10 min" and read 0 as no sample, so each sample a reboot
// missed needs an empty slot, or pre-off pressure plots as the last hours and the 3 h tendency reaches across the off time.
#define BARO_GAP_UNKNOWN_SLOTS 18   // the tendency's 3 h look-back: an unmeasured gap is at least this, so the tendency never spans it
static uint32_t baroGapSlots = 0;       // empty slots the boot marker wrote
static uint16_t baroGapHeadAfter = 0;   // head just after them: the samples taken since start here
static uint32_t baroGapPreEpoch = 0;    // the newest pre-gap sample's epoch
static uint32_t baroGapMarkMs = 0;      // millis() at the marker
static bool baroGapRemeasure = false;   // cold boot: measure again once the clock is real (baroGapService)
static bool baroGapPreReal = false;     // the pre-gap epoch was stamped by a real clock (baroEpochReal as loaded)
#define BARO_GAP_KEEP (BARO_GAP_UNKNOWN_SLOTS + 6)   // the 3 h floor plus an hour of samples taken before the clock is real
static uint16_t baroGapOldest[BARO_GAP_KEEP];   // the ring's oldest samples as the marker found them, put back if the gap shrinks

// Once per boot, from setup() after restoreSoftClock() and before the saveNVSDataFull() that persists the marked ring.
void baroMarkBootGap() {
  baroFirstSamplePending = true;
  if (!baroPressureHistory) return;
  bool any = false;
  for (uint16_t i = 0; i < BARO_HISTORY_SIZE && !any; i++) any = baroPressureHistory[i] != 0;
  if (!any) return;
  const uint32_t ivS = BARO_SAMPLE_INTERVAL_MS / 1000UL;
  const uint32_t eLast = (uint32_t)baroHistoryLastEpoch;
  const uint32_t now = (uint32_t)getCurrentTimestamp();   // 0 = no clock
  const bool measurable = eLast > 0 && now >= eLast;
  const uint32_t intervals = measurable ? (now - eLast) / ivS : 0;
  uint32_t slots = intervals >= 2 ? intervals - 1 : 0;   // the next sample fills the last interval
  const bool preReal = baroEpochReal;
  const bool exact = measurable && (softClockRetained || (clockIsReal() && preReal));   // one clock ran through the off time, or a real one at both ends
  if (!exact) {
    if (softClockRetained || g_bootSoftReset) {
      slots = 0;   // a firmware restart takes seconds; with no clock to measure, nothing is added
    } else {
      // Cold boot: the clock is the NVS estimate, which leaves out the off time.
      if (slots < BARO_GAP_UNKNOWN_SLOTS) slots = BARO_GAP_UNKNOWN_SLOTS;
      baroGapRemeasure = eLast > 0;
    }
  }
  // First sample: at the next 10-min slot after a short restart, so the cadence holds; at once after a gap.
  lastBaroSampleMs = millis() - ((slots == 0 && measurable) ? min(now - eLast, ivS) : ivS) * 1000UL;
  if (slots == 0) return;
  for (uint16_t i = 0; i < BARO_GAP_KEEP; i++) baroGapOldest[i] = baroPressureHistory[(baroHistoryHead + i) % BARO_HISTORY_SIZE];
  if (slots >= BARO_HISTORY_SIZE) {
    memset(baroPressureHistory, 0, BARO_HISTORY_SIZE * sizeof(uint16_t));
    prev_baroHistoryHead = 0xFFFF;   // head unchanged: the boot save must still store the cleared ring
  } else {
    for (uint32_t i = 0; i < slots; i++) baroPressureHistory[(baroHistoryHead + i) % BARO_HISTORY_SIZE] = 0;
    baroHistoryHead = (baroHistoryHead + slots) % BARO_HISTORY_SIZE;
  }
  baroGapSlots = slots;
  baroGapHeadAfter = baroHistoryHead;
  baroGapPreEpoch = eLast;
  baroGapPreReal = preReal;
  baroGapMarkMs = millis();
  // The tendency compares the live pressure with 18 slots before the newest FILLED slot, which stays pre-gap until a sample
  // lands, so the served epoch is 0 (unknown) until then. NVS keeps the newest empty slot's time for the next boot to measure from.
  baroGapNvsEpoch = !now ? 0 : exact ? eLast + slots * ivS : now - ivS;
  baroEpochReal = exact ? preReal : clockIsReal();
  baroHistoryLastEpoch = 0;
  queueConsoleMessageF("Barometer history: %lu empty slots for the time off (%s)", (unsigned long)slots,
                       exact ? "measured" : "length unknown, at least 3 h");
}

// Cold boot: the marker's gap is a floor and the clock an estimate. Once a real clock arrives, grow the gap to the measured off
// time, moving the samples taken since up with it, and put the newest sample's epoch on the real clock. Shrinks it only when
// the pre-off epoch was stamped by a real clock too (baroGapPreReal): one from a session with no real clock lags the truth, so
// a measurement under 3 h could still put a pre-off sample in the tendency's look-back.
void baroGapService() {
  if (!baroGapRemeasure || !clockIsReal() || demoPhase != DEMO_OFF || !baroPressureHistory) return;   // demo: the ring is its copy
  baroGapRemeasure = false;
  const uint32_t ivS = BARO_SAMPLE_INTERVAL_MS / 1000UL;
  const uint16_t n = BARO_HISTORY_SIZE;
  const int64_t markReal = (int64_t)timeBase + (int32_t)(baroGapMarkMs - (uint32_t)timeBaseMillis) / 1000;
  const uint16_t post = (uint16_t)((baroHistoryHead + n - baroGapHeadAfter) % n);   // samples taken since the marker
  if (post) { baroHistoryLastEpoch = timeBase + (int32_t)(lastBaroSampleMs - (uint32_t)timeBaseMillis) / 1000; baroEpochReal = true; }
  else if (baroGapNvsEpoch && markReal > (int64_t)ivS) { baroGapNvsEpoch = (uint32_t)(markReal - ivS); baroEpochReal = true; }
  if (markReal <= (int64_t)baroGapPreEpoch) return;
  const uint32_t intervals = (uint32_t)((markReal - (int64_t)baroGapPreEpoch) / ivS);
  const uint32_t want = intervals >= 2 ? intervals - 1 : 0;
  const bool shrink = baroGapPreReal && want < baroGapSlots;
  // A ring turned over since the marker (post would alias) or already past the gap has nothing left to move.
  if ((want <= baroGapSlots && !shrink) || baroGapSlots + post >= n
      || (uint32_t)(millis() - baroGapMarkMs) >= (uint32_t)(n - 1) * BARO_SAMPLE_INTERVAL_MS) return;
  if (shrink) {
    const uint32_t cut = baroGapSlots - want;
    const uint16_t h = baroHistoryHead;
    for (uint16_t i = 0; i < post; i++) baroPressureHistory[(baroGapHeadAfter + n - cut + i) % n] = baroPressureHistory[(baroGapHeadAfter + i) % n];   // oldest first
    // The cut slots at the head are the ring's oldest again: baroGapOldest goes back, slot j counted from the head the marker found.
    for (uint32_t i = 0; i < cut; i++) {
      const uint32_t j = want + post + i;
      baroPressureHistory[(h + n - cut + i) % n] = j < BARO_GAP_KEEP ? baroGapOldest[j] : 0;
    }
    baroHistoryHead = (h + n - cut) % n;
    if (!post && !want) { baroHistoryLastEpoch = baroGapPreEpoch; baroGapNvsEpoch = 0; }   // no gap after all: the pre-off sample is the newest again
    prev_baroHistoryHead = 0xFFFF;   // the boot save stored the 3 h floor
    queueConsoleMessageF("Barometer history: time off measured with the real clock, %lu empty slots", (unsigned long)want);
    return;
  }
  uint32_t grow = want - baroGapSlots;
  if (grow > (uint32_t)(n - post - baroGapSlots)) grow = n - post - baroGapSlots;   // every pre-off sample is older than the ring
  const uint16_t h = baroHistoryHead;
  for (uint16_t i = 1; i <= post; i++) baroPressureHistory[(h + grow + n - i) % n] = baroPressureHistory[(h + n - i) % n];   // newest first
  for (uint32_t i = 0; i < grow; i++) baroPressureHistory[(baroGapHeadAfter + i) % n] = 0;
  baroHistoryHead = (h + grow) % n;
  queueConsoleMessageF("Barometer history: time off measured with the real clock, %lu empty slots", (unsigned long)(baroGapSlots + grow));
}

// Leaving demo: the real ring is back as it was at entry (demoExitBegin, then loadNVSData), so the samples the demo span missed
// need empty slots as a reboot's do. From demoReloadWork(), while the loop's sampler is held (demoStoresBusy()). lastBaroSampleMs
// is the last real sample's again, so the next one is due at once; it waits for a real reading (demoExitBegin cleared baroPressure).
void baroMarkDemoGap() {
  baroFirstSamplePending = true;
  if (!baroPressureHistory) return;
  const uint32_t eLast = (uint32_t)baroHistoryLastEpoch;   // as stored at entry
  if (baroGapNvsEpoch) baroHistoryLastEpoch = 0;           // a boot gap still waiting for its first sample: served 0 again
  const uint32_t intervals = (uint32_t)(millis() - lastBaroSampleMs) / BARO_SAMPLE_INTERVAL_MS;
  const uint32_t slots = intervals >= 2 ? intervals - 1 : 0;   // the next sample fills the last interval
  if (slots == 0) return;
  if (slots >= BARO_HISTORY_SIZE) {
    memset(baroPressureHistory, 0, BARO_HISTORY_SIZE * sizeof(uint16_t));
    prev_baroHistoryHead = 0xFFFF;
  } else {
    for (uint32_t i = 0; i < slots; i++) baroPressureHistory[(baroHistoryHead + i) % BARO_HISTORY_SIZE] = 0;
    baroHistoryHead = (baroHistoryHead + slots) % BARO_HISTORY_SIZE;
  }
  // As at boot: the epoch is served as 0 until a sample lands, and NVS keeps the newest empty slot's time.
  if (eLast) baroGapNvsEpoch = eLast + slots * (BARO_SAMPLE_INTERVAL_MS / 1000UL);
  baroHistoryLastEpoch = 0;
  queueConsoleMessageF("Barometer history: %lu empty slots for the time in demo", (unsigned long)slots);
}
void initNVSCache() {
  // Session cache
  prev_ChargedEnergy = (uint32_t)ChargedEnergy;
  prev_DischrgdEnergy = (uint32_t)DischargedEnergy;
  prev_AltChrgdEnergy = (uint32_t)AlternatorChargedEnergy;
  prev_SolarEnergy = (uint32_t)SolarChargedEnergy;
  prev_AltFuelUsed = (int32_t)(AlternatorFuelUsed * 10);
  prev_EngineFuel = (int32_t)(EngineFuelUsed * 10);
  prev_EngineRunTime = (int32_t)EngineRunTime;
  prev_EngineCycles = (int32_t)EngineCycles;
  prev_AltOnTime = (int32_t)AlternatorOnTime;
  prev_ChargeCycleEnergy = (uint32_t)ChargeCycleEnergy;
  prev_TotalDist = (int32_t)(TotalDistance * 100);
  prev_AvgSpeed = (int32_t)(AvgSpeed * 100);
  prev_AvgSOC = (int32_t)(AvgSOC * 100);

  prev_ChargedEnergy_AllTime = (uint32_t)ChargedEnergy_AllTime;
  prev_DischrgdEnergy_AllTime = (uint32_t)DischargedEnergy_AllTime;
  prev_AltChrgdEnergy_AllTime = (uint32_t)AlternatorChargedEnergy_AllTime;
  prev_SolarEnergy_AllTime = (uint32_t)SolarChargedEnergy_AllTime;
  prev_AltFuelUsed_AllTime = (int32_t)(AlternatorFuelUsed_AllTime * 10);
  prev_EngineFuel_AllTime = (int32_t)(EngineFuelUsed_AllTime * 10);
  prev_EngineRunTime_AllTime = (int32_t)EngineRunTime_AllTime;
  prev_perfSailSeconds = (int32_t)perfSailSeconds;
  prev_perfMotorSeconds = (int32_t)perfMotorSeconds;
  prev_EngineCycles_AllTime = (int32_t)EngineCycles_AllTime;
  prev_AltOnTime_AllTime = (int32_t)AlternatorOnTime_AllTime;
  prev_FieldHeatLimS = g_fieldHeatLimS;
  prev_FieldCurLimS = g_fieldCurLimS;
  prev_FieldHeatLimSes = g_fieldHeatLimSesS;
  prev_FieldCurLimSes = g_fieldCurLimSesS;
  prev_ChargeCycles_AllTime = (int32_t)ChargeCycles_AllTime;
  prev_UsageOpenTime_AllTime = (int32_t)UsageOpenTime_AllTime;
  prev_UsageOpens_AllTime = (int32_t)UsageOpens_AllTime;
  prev_UsageDays_AllTime = (int32_t)UsageDays_AllTime;
  prev_TotalDist_AllTime = (int32_t)(TotalDistance_AllTime * 100);
  prev_AvgSpeed_AllTime = (int32_t)(AvgSpeed_AllTime * 100);
  prev_spdAccum_AllTime = speedAccumulator_AllTime;
  prev_spdTime_AllTime  = (uint32_t)totalSpeedSampleTime_AllTime;
  prev_spdAccum = speedAccumulator;
  prev_spdTime  = (uint32_t)totalSpeedSampleTime;
  prev_vltAccum_AllTime = voltageAccumulator_AllTime;
  prev_vltTime_AllTime  = (uint32_t)totalVoltageSampleTime_AllTime;
  prev_pwrTime_AllTime  = (uint32_t)totalPoweredTime_AllTime;
  prev_timeSinceLastOverheat = timeSinceLastOverheat;
  prev_AvgSOC_AllTime = (int32_t)(AvgSOC_AllTime * 100);

  // Battery state
  prev_SOC_percent = (int32_t)SOC_percent;
  prev_CoulombCount = (int32_t)CoulombCount_Ah_scaled;

  prev_SessionDur = (uint32_t)CurrentSessionDuration;
  prev_MaxLoop = (int32_t)MaxLoopTime;
  prev_MinHeap = (int32_t)MinFreeHeap;

  // System health
  prev_PowerCycles = (int32_t)totalPowerCycles;

  // Thermal stress
  prev_InsulDamage = CumulativeInsulationDamage;
  prev_GreaseDamage = CumulativeGreaseDamage;
  prev_BrushDamage = CumulativeBrushDamage;

  prev_zfValid = zfValid;
  prev_zfSensor = zfSensor;
  prev_zfC = zfC;
  prev_zfB = zfB;
  prev_zfR2 = zfR2;
  prev_zfLastEpoch = zfLastEpoch;

  // Sailing metrics cached
  prev_sailing_days_alltime = sailing_days_alltime;
  prev_sailing_dist_alltime = sailing_dist_alltime;
  prev_alt_power_max_alltime_w = alt_power_max_alltime_w;
  prev_solar_power_max_alltime_w = solar_power_max_alltime_w;

  prev_imu_capsize_count = imu_capsize_count;
  prev_imu_pitchpole_count = imu_pitchpole_count;
  prev_imu_slam_count_lifetime = imu_slam_count_lifetime;
  prev_faAnomalyCount = faAnomalyCount;
  prev_imu_heel_max_lifetime = imu_heel_max_lifetime;
  prev_imu_pitch_max_lifetime = imu_pitch_max_lifetime;
  prev_imu_slam_peak_lifetime = imu_slam_peak_lifetime;
  // Sea state minute counters (prev_ shadow sync).
  prev_imu_min_moving_gentle   = imu_min_moving_gentle;
  prev_imu_min_moving_moderate = imu_min_moving_moderate;
  prev_imu_min_moving_rough    = imu_min_moving_rough;
  prev_imu_min_moving_extreme  = imu_min_moving_extreme;
  prev_imu_min_stat_gentle     = imu_min_stat_gentle;
  prev_imu_min_stat_moderate   = imu_min_stat_moderate;
  prev_imu_min_stat_rough      = imu_min_stat_rough;
  prev_imu_min_stat_extreme    = imu_min_stat_extreme;
  prev_MaxSpeed             = MaxSpeed;
  prev_MaxSpeed_AllTime     = MaxSpeed_AllTime;
  prev_LongestTrip_AT       = (int32_t)(LongestSingleTrip_Nm_AllTime * 100);
  prev_CurrTripDist         = (int32_t)(currentTripDistanceNm * 100);
  prev_CurrTripEpoch        = currentTripLastUpdateEpoch;
  prev_Max24hrDist_AT       = (int32_t)(Max24hrDistance_AllTime * 100);
  prev_DeepAnchor_AT        = (int32_t)(DeepestAnchorage_Ft_AllTime * 10);
  prev_BestUpVMG_AT         = (int32_t)(best_upwind_vmg_alltime * 100);
  prev_GaleHrs_AT           = (int32_t)(longest_gale_duration_hours_alltime * 100);
  prev_faSesPkpk            = (int32_t)(faSesPkpkWorstA * 100);
  prev_faSesPeakA           = (int32_t)(faSesPeakWorstA * 100);
  prev_faSesPeakHz          = (int32_t)(faSesPeakWorstHz * 10);
  prev_faDomAmp             = (int32_t)faDomAmpAX100;
  prev_faDomFreq            = (int32_t)faDomFreqHzX10;
  prev_faDomRpm             = (int32_t)faDomRpm;
  prev_faDomAmps            = (int32_t)(faDomAmpsA * 10);
  prev_faDomTmp             = (isnan(faDomTempF) ? INT32_MIN : (int32_t)(faDomTempF * 10));
  prev_faDomEp              = (int32_t)faDomEpoch;
  prev_faSPkAmp             = (int32_t)(faSesPkpkAmpsA * 10);
  prev_faSPkTmp             = (isnan(faSesPkpkTempF) ? INT32_MIN : (int32_t)(faSesPkpkTempF * 10));
  prev_faSPkRpm             = (int32_t)faSesPkpkRpm;
  prev_faSPkEp              = (int32_t)faSesPkpkEpoch;
  prev_MeasAmpsMax          = MeasuredAmpsMax;
  prev_MeasAmpsMax_AllTime  = MeasuredAmpsMax_AllTime;
  prev_RPMMax               = RPMMax;
  prev_RPMMax_AllTime       = RPMMax_AllTime;
  prev_IBVMax               = IBVMax;
  prev_PeakV_AllTime        = PeakVoltage_AllTime;
  prev_MinVoltage           = MinVoltage;
  prev_MinVoltage_AllTime   = MinVoltage_AllTime;
  prev_board_temp_max       = board_temp_max_alltime;
  prev_board_temp_min       = board_temp_min_alltime;
  prev_baro_max             = baro_pressure_max_alltime;
  prev_baro_min             = baro_pressure_min_alltime;
  prev_MaxTempTherm         = MaxTemperatureThermistor;
  prev_MaxTempTherm_AllTime = MaxTemperatureThermistor_AllTime;
  prev_MaxAltTempF          = MaxAlternatorTemperatureF;
  prev_MaxAltTempF_AllTime  = MaxAlternatorTemperatureF_AllTime;
  prev_MaxWindApp           = max_wind_speed_apparent_alltime;
  prev_MaxWindTrue          = max_wind_speed_true_alltime;
  prev_UVToday              = UVToday;
  prev_UVTomorrow           = UVTomorrow;
  prev_UVDay2               = UVDay2;
}
String getSubtypeString(esp_partition_type_t type, esp_partition_subtype_t subtype) {
  if (type == ESP_PARTITION_TYPE_APP) {
    switch (subtype) {
      case ESP_PARTITION_SUBTYPE_APP_FACTORY: return "factory";
      case ESP_PARTITION_SUBTYPE_APP_OTA_0: return "ota_0";
      case ESP_PARTITION_SUBTYPE_APP_OTA_1: return "ota_1";
      default: return "app_unknown";
    }
  } else if (type == ESP_PARTITION_TYPE_DATA) {
    switch (subtype) {
      case ESP_PARTITION_SUBTYPE_DATA_NVS: return "nvs";
      case ESP_PARTITION_SUBTYPE_DATA_OTA: return "otadata";
      case ESP_PARTITION_SUBTYPE_DATA_LITTLEFS: return "littlefs";
      case ESP_PARTITION_SUBTYPE_DATA_SPIFFS: return "spiffs";
      case ESP_PARTITION_SUBTYPE_DATA_COREDUMP: return "coredump";
      default: return "data_unknown";
    }
  }
  return "unknown";
}
void checkExpectedPartition(const char *name, esp_partition_type_t type, esp_partition_subtype_t subtype, size_t expectedSize) {
  const esp_partition_t *partition = esp_partition_find_first(type, subtype, name);
  if (partition) {
    bool sizeOK = (partition->size == expectedSize);
    Serial.printf("  ✅ %s: Found at 0x%X, size %d bytes %s\n",
                  name, partition->address, partition->size,
                  sizeOK ? "✓" : "❌ SIZE MISMATCH!");
  } else {
    Serial.printf("  ❌ %s: NOT FOUND!\n", name);
  }
}
