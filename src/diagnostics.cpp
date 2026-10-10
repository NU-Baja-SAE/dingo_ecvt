/**
 * @file diagnostics.cpp
 * @brief Hardware diagnostics firmware for the DRV8462 driver and quadrature encoder.
 *
 * Built only in the `diagnostics` PlatformIO environment (-DDIAGNOSTICS), which
 * replaces the normal controller firmware in main.cpp. The controller, motor
 * timer, and CAN are not started, so nothing moves unless a motion test is run.
 *
 * Usage: pio run -e diagnostics -t upload -t monitor, then use the serial menu.
 */
#ifdef DIAGNOSTICS

#include <Arduino.h>
#include "config.h"
#include "DRV8462.h"
#include "encoder.h"

/**
 * @brief Motion test parameters.
 */
#define DIAG_MOVE_STEPS 1600                // half a revolution, must be <= MAX_PULSES
#define DIAG_STEP_TOLERANCE 0.05f           // allowed encoder vs commanded error (fraction)
#define DIAG_RETURN_TOLERANCE_STEPS 20      // allowed error after a forward + reverse move
#define DIAG_NOISE_LIMIT_COUNTS 2           // allowed encoder drift while holding still
#define DIAG_RMT_TIMEOUT_MS 5000

static const int DIAG_SPEEDS_HZ[] = {400, 1600, 4000};

DRV8462 driver;
Encoder encoder(ENCODER_A_PIN, ENCODER_B_PIN, ENCODER_COUNTER_ID);

static int passCount = 0;
static int warnCount = 0;
static int failCount = 0;

enum Result { RESULT_PASS, RESULT_WARN, RESULT_FAIL, RESULT_INFO };

static void report(Result result, const char *name, const char *fmt = nullptr, ...)
{
    const char *tag = "INFO";
    switch (result)
    {
    case RESULT_PASS: tag = "PASS"; passCount++; break;
    case RESULT_WARN: tag = "WARN"; warnCount++; break;
    case RESULT_FAIL: tag = "FAIL"; failCount++; break;
    case RESULT_INFO: break;
    }

    Serial.printf("[%s] %-28s", tag, name);
    if (fmt)
    {
        char buf[192];
        va_list args;
        va_start(args, fmt);
        vsnprintf(buf, sizeof(buf), fmt, args);
        va_end(args);
        Serial.print(buf);
    }
    Serial.println();
}

static void resetResults()
{
    passCount = warnCount = failCount = 0;
}

static void printSummary()
{
    Serial.println("----------------------------------------");
    Serial.printf("Summary: %d passed, %d warnings, %d failed\n", passCount, warnCount, failCount);
    Serial.println(failCount == 0 ? "RESULT: OK" : "RESULT: HARDWARE PROBLEM DETECTED");
    Serial.println("----------------------------------------");
}

/**
 * @brief Block until a key is received and return it (lowercase).
 */
static char waitForKey()
{
    while (!Serial.available())
    {
        delay(10);
    }
    char c = tolower(Serial.read());
    while (Serial.available()) // drop trailing CR/LF
    {
        Serial.read();
    }
    return c;
}

static bool confirm(const char *prompt)
{
    Serial.printf("%s [y/N]: ", prompt);
    char c = waitForKey();
    Serial.println(c);
    return c == 'y';
}

/**
 * @brief Decode and print the DRV8462 fault/diagnostic registers.
 * @return true if any fault bits are set.
 */
static bool printFaultRegisters()
{
    uint16_t fault = driver.readRegister(SPI_FAULT);
    uint16_t diag1 = driver.readRegister(SPI_DIAG1);
    uint16_t diag2 = driver.readRegister(SPI_DIAG2);
    uint16_t diag3 = driver.readRegister(SPI_DIAG3);

    Serial.printf("  FAULT=0x%02X DIAG1=0x%02X DIAG2=0x%02X DIAG3=0x%02X\n", fault, diag1, diag2, diag3);

    if (fault & UVLO_MASK)      Serial.println("    UVLO: motor supply (VM) undervoltage - is VM powered?");
    if (fault & CPUV_MASK)      Serial.println("    CPUV: charge pump undervoltage - check CP capacitors / VM");
    if (fault & OCP_MASK)       Serial.println("    OCP: overcurrent - check motor wiring for shorts (see DIAG1)");
    if (fault & STL_MASK)       Serial.println("    STL: motor stall detected");
    if (fault & OT_MASK)        Serial.println("    OT: overtemperature warning/shutdown");
    if (fault & OL_MASK)        Serial.println("    OL: open load - a motor coil is disconnected");
    if (fault & SPI_ERROR_MASK) Serial.println("    SPI_ERROR: driver saw a malformed SPI frame");

    if (diag1)
    {
        Serial.printf("    DIAG1 OCP on:%s%s%s%s%s%s%s%s\n",
                      diag1 & OCP_HS1_A_MASK ? " HS1_A" : "", diag1 & OCP_LS1_A_MASK ? " LS1_A" : "",
                      diag1 & OCP_HS2_A_MASK ? " HS2_A" : "", diag1 & OCP_LS2_A_MASK ? " LS2_A" : "",
                      diag1 & OCP_HS1_B_MASK ? " HS1_B" : "", diag1 & OCP_LS1_B_MASK ? " LS1_B" : "",
                      diag1 & OCP_HS2_B_MASK ? " HS2_B" : "", diag1 & OCP_LS2_B_MASK ? " LS2_B" : "");
    }
    if (diag2 & OL_A_MASK) Serial.println("    OL_A: coil A open");
    if (diag2 & OL_B_MASK) Serial.println("    OL_B: coil B open");
    if (diag2 & OTS_MASK)  Serial.println("    OTS: overtemperature shutdown");
    if (diag2 & OTW_MASK)  Serial.println("    OTW: overtemperature warning");
    if (!(diag3 & NPOR_MASK)) Serial.println("    NPOR=0: logic supply (VCC) brownout since last fault clear");

    return (fault & ~FAULT_MASK) != 0 || diag1 != 0 || (diag2 & (OL_A_MASK | OL_B_MASK | OTS_MASK | OTW_MASK)) != 0;
}

/**
 * @brief Check that the DRV8462 answers SPI frames with a valid status byte.
 */
static bool testSpiFrame()
{
    driver.readRegister(SPI_FAULT);
    uint8_t status = driver.getLastStatusByte();

    if ((status & 0xC0) == 0xC0 && status != 0xFF)
    {
        report(RESULT_PASS, "SPI status frame", "status=0x%02X", status);
        return true;
    }

    if (status == 0x00)
    {
        report(RESULT_FAIL, "SPI status frame",
               "status=0x00: no response. Check SDO->MISO wiring, nSCS, nSLEEP high, VM power");
    }
    else if (status == 0xFF)
    {
        report(RESULT_FAIL, "SPI status frame",
               "status=0xFF: MISO floating/stuck high. Check SDO wiring and nSCS");
    }
    else
    {
        report(RESULT_FAIL, "SPI status frame",
               "status=0x%02X: top bits not 0b11. Check SPI mode/clock and signal integrity", status);
    }
    return false;
}

/**
 * @brief Write test patterns to a register and read them back.
 *
 * Uses CTRL11 (run current DAC); outputs are disabled during this test and the
 * original value is restored afterwards.
 */
static void testSpiLoopback()
{
    static const uint8_t patterns[] = {0x00, 0xFF, 0x55, 0xAA, RUN_MOTOR_CURRENT};
    uint16_t original = driver.readRegister(SPI_CTRL11);
    int mismatches = 0;

    for (uint8_t pattern : patterns)
    {
        driver.writeRegister(SPI_CTRL11, pattern);
        uint16_t readback = driver.readRegister(SPI_CTRL11);
        if (readback != pattern)
        {
            Serial.printf("  wrote 0x%02X, read 0x%02X\n", pattern, readback);
            mismatches++;
        }
    }

    driver.writeRegister(SPI_CTRL11, original);

    if (mismatches == 0)
    {
        report(RESULT_PASS, "SPI write/readback", "%d patterns OK", (int)sizeof(patterns));
    }
    else
    {
        report(RESULT_FAIL, "SPI write/readback",
               "%d/%d mismatched. Check SDI (MOSI) wiring or SPI LOCK bits in CTRL3",
               mismatches, (int)sizeof(patterns));
    }
}

/**
 * @brief Verify the configuration written by DRV8462::begin() stuck.
 */
static void testDriverConfig()
{
    uint16_t ctrl8 = driver.readRegister(SPI_CTRL8);
    report(RESULT_INFO, "Silicon revision", "REV_ID=%u", (ctrl8 & REV_ID_MASK) >> 4);

    uint16_t ctrl10 = driver.readRegister(SPI_CTRL10);
    uint16_t ctrl11 = driver.readRegister(SPI_CTRL11);
    if (ctrl10 == HOLD_MOTOR_CURRENT && ctrl11 == RUN_MOTOR_CURRENT)
    {
        report(RESULT_PASS, "Current config", "hold=%u run=%u", ctrl10, ctrl11);
    }
    else
    {
        report(RESULT_FAIL, "Current config", "hold=%u (want %u) run=%u (want %u)",
               ctrl10, HOLD_MOTOR_CURRENT, ctrl11, RUN_MOTOR_CURRENT);
    }

    uint16_t atq10 = driver.readRegister(SPI_ATQ_CTRL10);
    if (!ATQ_ENABLE || (atq10 & ATQ_EN_MASK))
    {
        report(RESULT_PASS, "Auto torque config", "ATQ_CTRL10=0x%02X", atq10);
    }
    else
    {
        report(RESULT_WARN, "Auto torque config", "ATQ_EN not set (ATQ_CTRL10=0x%02X)", atq10);
    }
}

/**
 * @brief Clear latched faults, then check what is still asserted.
 */
static void testFaults(const char *name)
{
    driver.clearFaults();
    delay(5);
    if (printFaultRegisters())
    {
        report(RESULT_FAIL, name, "fault bits set after clear (see above)");
    }
    else
    {
        report(RESULT_PASS, name, "no faults");
    }
}

/**
 * @brief Report encoder pin levels and check the count is stable while idle.
 */
static void testEncoderStatic()
{
    int a = gpio_get_level(ENCODER_A_PIN);
    int b = gpio_get_level(ENCODER_B_PIN);
    report(RESULT_INFO, "Encoder pin levels", "A=%d B=%d (GPIO34/35 are input-only, need external pull-ups)", a, b);

    int start = encoder.getCount();
    int minCount = start;
    int maxCount = start;
    for (int i = 0; i < 100; i++)
    {
        delay(10);
        int count = encoder.getCount();
        minCount = min(minCount, count);
        maxCount = max(maxCount, count);
    }

    int drift = maxCount - minCount;
    if (drift <= DIAG_NOISE_LIMIT_COUNTS)
    {
        report(RESULT_PASS, "Encoder noise (1s idle)", "drift=%d counts", drift);
    }
    else
    {
        report(RESULT_WARN, "Encoder noise (1s idle)",
               "drift=%d counts while holding still. Check shielding/grounding/pull-ups, or shaft was moving",
               drift);
    }
}

/**
 * @brief Step the motor and compare encoder movement against the commanded steps.
 * @return Encoder delta in steps.
 */
static int moveAndMeasure(int steps, int speedHz, int &edgesSeen)
{
    int startSteps = encoder.getSteps();
    int lastA = gpio_get_level(ENCODER_A_PIN);
    int lastB = gpio_get_level(ENCODER_B_PIN);
    edgesSeen = 0;

    driver.moveSteps(steps, speedHz);

    // Poll the raw pins while the RMT sends pulses, to tell a dead encoder from a stalled motor.
    unsigned long start = millis();
    while (rmt_wait_tx_done(RMT_CHANNEL, 0) != ESP_OK && millis() - start < DIAG_RMT_TIMEOUT_MS)
    {
        int a = gpio_get_level(ENCODER_A_PIN);
        int b = gpio_get_level(ENCODER_B_PIN);
        edgesSeen += (a != lastA) + (b != lastB);
        lastA = a;
        lastB = b;
    }
    delay(100); // let the rotor settle

    return encoder.getSteps() - startSteps;
}

/**
 * @brief Run forward/reverse moves at several speeds and verify encoder feedback.
 */
static void testMotion()
{
    Serial.println();
    Serial.printf("Motion test: moves the motor +/-%d steps (%.2f rev) at %d speeds.\n",
                  DIAG_MOVE_STEPS, (float)DIAG_MOVE_STEPS / STEPS_PER_REVOLUTION,
                  (int)(sizeof(DIAG_SPEEDS_HZ) / sizeof(DIAG_SPEEDS_HZ[0])));
    Serial.println("The sheave is NOT homed. Make sure it is away from the ends of travel.");
    if (!confirm("Run motion test?"))
    {
        Serial.println("Skipped.");
        return;
    }

    // Auto torque can drop the coil current as low as ATQ_TRQ_MIN; running without it
    // separates "current too low for the load" from wiring/encoder problems.
    uint16_t atqCtrl10 = driver.readRegister(SPI_ATQ_CTRL10);
    bool disableAtq = (atqCtrl10 & ATQ_EN_MASK) && confirm("Disable auto torque (fixed RUN_MOTOR_CURRENT) for this test?");
    if (disableAtq)
    {
        driver.writeRegister(SPI_ATQ_CTRL10, atqCtrl10 & ~ATQ_EN_MASK);
    }
    report(RESULT_INFO, "Auto torque", (atqCtrl10 & ATQ_EN_MASK) && !disableAtq ? "on" : "off");

    driver.clearFaults();
    driver.enable();
    delay(50);

    // Outputs are now energized, so open-load detection is meaningful.
    testFaults("Driver faults (enabled)");

    for (int speedHz : DIAG_SPEEDS_HZ)
    {
        char name[32];
        int edges = 0;

        int forward = moveAndMeasure(DIAG_MOVE_STEPS, speedHz, edges);
        float ratio = (float)forward / DIAG_MOVE_STEPS;
        snprintf(name, sizeof(name), "Forward @ %d Hz", speedHz);

        if (fabsf(ratio - 1.0f) <= DIAG_STEP_TOLERANCE)
        {
            report(RESULT_PASS, name, "cmd=%d enc=%d", DIAG_MOVE_STEPS, forward);
        }
        else if (fabsf(ratio + 1.0f) <= DIAG_STEP_TOLERANCE)
        {
            report(RESULT_FAIL, name, "cmd=%d enc=%d: direction inverted. Swap encoder A/B or motor DIR",
                   DIAG_MOVE_STEPS, forward);
        }
        else if (abs(forward) <= 2)
        {
            if (edges > 0)
            {
                report(RESULT_FAIL, name, "enc=%d but %d pin edges seen: PCNT not counting (check unit/pin config)",
                       forward, edges);
            }
            else
            {
                report(RESULT_FAIL, name,
                       "enc=%d, no pin edges: motor did not turn (check STEP/DIR/ENABLE, coils) or encoder unpowered",
                       forward);
            }
        }
        else
        {
            report(RESULT_FAIL, name, "cmd=%d enc=%d (%.0f%%): missed steps/stall, or COUNT_PER_REV/STEPS_PER_REVOLUTION wrong",
                   DIAG_MOVE_STEPS, forward, ratio * 100.0f);
        }

        int reverse = moveAndMeasure(-DIAG_MOVE_STEPS, speedHz, edges);
        int returnError = forward + reverse;
        snprintf(name, sizeof(name), "Return @ %d Hz", speedHz);
        if (abs(returnError) <= DIAG_RETURN_TOLERANCE_STEPS)
        {
            report(RESULT_PASS, name, "enc=%d, net error=%d steps", reverse, returnError);
        }
        else
        {
            report(RESULT_FAIL, name, "enc=%d, net error=%d steps: lost steps in reverse or encoder slipping",
                   reverse, returnError);
        }

        if (printFaultRegisters())
        {
            report(RESULT_FAIL, "Driver faults after move");
        }
        driver.clearFaults();
    }

    driver.disable();
    if (disableAtq)
    {
        driver.writeRegister(SPI_ATQ_CTRL10, atqCtrl10);
    }
}

/**
 * @brief Stream encoder count and pin levels so the shaft can be turned by hand.
 */
static void watchEncoder()
{
    driver.disable();
    Serial.println("Driver disabled. Turn the motor shaft by hand; press any key to stop.");
    Serial.printf("Expect %d steps per revolution; turning in the motor's + direction should count up.\n",
                  STEPS_PER_REVOLUTION);

    while (!Serial.available())
    {
        Serial.printf(">enc_count:%d\n>enc_steps:%d\n>enc_A:%d\n>enc_B:%d\n",
                      encoder.getCount(),
                      encoder.getSteps(),
                      gpio_get_level(ENCODER_A_PIN),
                      gpio_get_level(ENCODER_B_PIN));
        delay(100);
    }
    waitForKey();
}

static void dumpRegisters()
{
    Serial.println("Register dump:");
    for (uint8_t addr = SPI_FAULT; addr <= SPI_SILENTSTEP_CTRL5; addr++)
    {
        Serial.printf("  0x%02X = 0x%02X%s", addr, driver.readRegister(addr), (addr % 4 == 3) ? "\n" : "");
    }
    Serial.printf("\n  0x%02X = 0x%02X\n", SPI_CTRL14, driver.readRegister(SPI_CTRL14));
}

/**
 * @brief Non-moving checks: SPI link, driver config, faults, encoder idle.
 */
static void runStaticTests()
{
    Serial.println("\n=== DRV8462 communication ===");
    if (testSpiFrame())
    {
        testSpiLoopback();
        testDriverConfig();
        testFaults("Driver faults (disabled)");
    }
    else
    {
        Serial.println("  Skipping remaining driver tests: SPI link is down.");
    }

    Serial.println("\n=== Encoder ===");
    testEncoderStatic();
}

static void printMenu()
{
    Serial.println();
    Serial.println("Dingo ECVT diagnostics");
    Serial.println("  a - run all tests (static + motion)");
    Serial.println("  s - static tests only (SPI, faults, encoder idle; motor does not move)");
    Serial.println("  m - motion test (motor moves)");
    Serial.println("  w - watch encoder live (turn shaft by hand)");
    Serial.println("  f - read and decode fault registers");
    Serial.println("  c - clear driver faults");
    Serial.println("  r - dump all driver registers");
    Serial.println("  h - show this menu");
}

void setup()
{
    Serial.begin(115200);
    delay(500);

    Serial.println("\nInitializing DRV8462 (outputs disabled)...");
    driver.begin();
    driver.disable();

    resetResults();
    runStaticTests();
    printSummary();
    printMenu();
}

void loop()
{
    char c = waitForKey();
    switch (c)
    {
    case 'a':
        resetResults();
        runStaticTests();
        testMotion();
        printSummary();
        break;
    case 's':
        resetResults();
        runStaticTests();
        printSummary();
        break;
    case 'm':
        resetResults();
        testMotion();
        printSummary();
        break;
    case 'w':
        watchEncoder();
        break;
    case 'f':
        printFaultRegisters();
        break;
    case 'c':
        driver.clearFaults();
        Serial.println("Faults cleared.");
        break;
    case 'r':
        dumpRegisters();
        break;
    default:
        printMenu();
        break;
    }
}

#endif // DIAGNOSTICS
