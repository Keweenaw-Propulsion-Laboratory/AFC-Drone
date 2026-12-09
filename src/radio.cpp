#include "radio.h"
#include "Arduino.h"
#include <cstdarg>
#include <cstring>
#include "circular_buffer.h"
#include <cstdint>

#include "drone.h"
#include "gimbal.h"
#include "gyro.h"
#include "usb.h"
#include "motor.h"
#include "configs.h"
#include "battery.h"
#include "logger.h"

namespace Radio {

/**Minimum time to wait in ms between transmissions */
static constexpr uint32_t RX_WINDOW_MIN = 10;

static constexpr float RF69_FREQ  = 915.0f;

static constexpr int RFM69_CS = 10;
static constexpr int RFM69_INT = 40;
static constexpr int RFM69_RST = 41;  

/**
 * RH_RF69 with the moment of every DIO0 interrupt recorded.
 *
 * DIO0 rises on PacketSent while transmitting and on PayloadReady while
 * receiving, both at a fixed point at the end of a packet. Stamping micros()
 * there, instead of when loop() notices the packet, is what makes the clock
 * sync with the base station good to microseconds rather than to however long
 * a loop pass takes. RadioHead's own _lastPreambleTime is only millis().
 *
 * RadioHead attaches its isr0() in init(); attachTimedInterrupt() replaces that
 * with timedIsr(), which stamps the time and then runs the driver's normal
 * handler.
 */
class TimedRF69 : public RH_RF69 {
public:
    TimedRF69(uint8_t cs, uint8_t irq) : RH_RF69(cs, irq), irqPin(irq) { self = this; }

    /** Call after init(), which attached RadioHead's own handler. */
    void attachTimedInterrupt() {
        attachInterrupt(digitalPinToInterrupt(irqPin), timedIsr, RISING);
    }

    /** micros() at PayloadReady of the packet waiting in the rx buffer. */
    uint32_t lastRxUs() const { return rxUs; }

    /** micros() at PacketSent of the most recent transmission. */
    uint32_t lastTxDoneUs() const { return txDoneUs; }

    /** +1 per PacketSent; tells a caller its packet has gone out. */
    uint32_t txDoneCount() const { return txDone; }

private:
    static void timedIsr() {
        const uint32_t now = micros();
        const RHMode before = self->_mode;
        self->handleInterrupt();
        if (before == RHModeTx && self->_mode != RHModeTx) {
            self->txDoneUs = now;
            self->txDone = self->txDone + 1;
        } else if (before == RHModeRx && self->_rxBufValid) {
            self->rxUs = now;
        }
    }

    static TimedRF69* self;
    const uint8_t irqPin;
    volatile uint32_t rxUs = 0;
    volatile uint32_t txDoneUs = 0;
    volatile uint32_t txDone = 0;
};

TimedRF69* TimedRF69::self = nullptr;

// Initialize static variables
static TimedRF69 radio(RFM69_CS, RFM69_INT); // Construct the radio driver
static uint8_t radioPacketNum = 0; // Set packet number to zero;

static int16_t avgRSSI = 0;

/** Rolling average RSSI of received packets, in dBm. */
int16_t getAvgRSSI() {return avgRSSI;}
static float rollingRssi = 0.0f;
static bool rollingRssiInitialized = false;

constexpr float RSSI_ALPHA = 0.1f;

static uint32_t lastTxTime = 0; /** Last transmission time */

static constexpr uint8_t TX_SIZE = 16;
static constexpr uint8_t RX_SIZE = 16;

static Circular_Buffer<DataPacket, TX_SIZE> txBuffer; // 16 message tx buffer
static Circular_Buffer<DataPacket, RX_SIZE> rxBuffer; // 16 message rx buffer

static uint16_t txDropped = 0; /** Number of dropped tx packets */

static SetupStates setupState = SetupStates::RESET1;

/** Stage 2 state: whether the base station has answered our connection ping. */
static LinkStates linkState = LinkStates::DISCONNECTED;
static uint32_t lastLinkPingTime = 0;

/** How long to wait for an ACK before re-sending the connection ping. */
static constexpr uint32_t LINK_RETRY_MS = 1000;

static void updateLink();

// MARK: Clock sync state
//
// The pong whose PacketSent we are waiting for, and the last one whose t3 is
// known. See Radio::TimePong_t.
static bool pongInFlight = false;
static uint8_t pongInFlightSeq = 0;
static uint32_t pongInFlightRxUs = 0;
static uint32_t pongInFlightTxCount = 0;

static bool havePrevPong = false;
static uint8_t prevPongSeq = 0;
static uint16_t prevPongTxMinusRx = TIME_PONG_NO_PREV;

static void handleTimePing(Message msg, uint32_t rxUs);
static void serviceTimePong();
static void sendMessageFirst(Message data, MessageType type);

static void handleCommand(Message msg);
static void handleConfig(Message msg);
// TODO: not yet wired into the update() dispatch - the SETUP case currently
// handles the base-station ACK inline. Kept as the hook for the rest of the
// handshake; [[maybe_unused]] so internal linkage does not trip -Werror.
[[maybe_unused]] static void handleSetup(Message msg);

/** Adds message to radio queue */
static void sendMessage(Message data, MessageType type);

// MARK: Health monitoring state
//
// Written to the SD log through Logger::note() (and echoed over USB), because
// the vehicle normally runs with no USB host attached. See checkHealth().

/** A packet of this size is on the air for a few ms; anything past this is a fault. */
static constexpr uint32_t TX_TIMEOUT_MS = 100;
/** How often the module's registers are read back and compared to what we set. */
static constexpr uint32_t HEALTH_INTERVAL_MS = 1000;
/** How often a one-line radio summary goes to the log. */
static constexpr uint32_t SUMMARY_INTERVAL_MS = 5000;
/** No packet received for this long is noted once, until one arrives again. */
static constexpr uint32_t RX_SILENT_MS = 2000;
/** Minimum spacing between recovery attempts while the module stays broken. */
static constexpr uint32_t REINIT_RETRY_MS = 1000;
/** RegVersion of a working RFM69 / SX1231. */
static constexpr uint8_t RFM69_VERSION = 0x24;

static uint32_t txStartMs = 0;      /** millis() when the packet now on the air was started */
static uint32_t txCount = 0;        /** Packets handed to the module since boot */
static uint32_t rxCount = 0;        /** Packets received since boot */
static uint32_t lastRxMs = 0;       /** millis() of the last packet received */
static bool rxSilentNoted = false;  /** RX_SILENT_MS has been noted and not yet cleared */
static uint16_t txTimeouts = 0;     /** Transmissions that never reported PacketSent */
static uint16_t configLosses = 0;   /** Times the module was found with its config gone */
static uint16_t reinits = 0;        /** Successful recovery resets */
static bool radioFaulted = false;   /** Module needs a reset before it is used again */
static uint32_t lastReinitMs = 0;
static uint32_t lastHealthMs = 0;
static uint32_t lastSummaryMs = 0;

/**
 * Registers that hold settings we write and that a module reset returns to
 * their defaults: carrier frequency (3 bytes) and PA level. Read back right
 * after configuration; any later mismatch means the module lost power or reset.
 */
static uint32_t expectedSignature = 0;

static bool applyConfig();
static uint32_t readSignature();
static void checkHealth(uint32_t now);
static void radioNote(const char* fmt, ...) __attribute__((format(printf, 1, 2)));


// MARK: Setup
/**
 * Performs setup on the radio module.
 * 
 * @return Will return true if stage completed successfully
 * Will return false if an error occured. All errors should
 * be treated as fatal
 */
bool setup() {

    // A variable to help with timing during the setup process
    static uint32_t setupTimer;

    // Checked here rather than only in update(), because the RESET1 case below
    // drives the reset line and RADIO_INIT reads the RFM69 version register.
    // With no module fitted, MISO floats and init() fails, which the caller
    // treats as a fatal setup error.
    if (!Configs::get().radioEnabled) {
        if (setupState != SetupStates::DISABLED) {
            setupState = SetupStates::DISABLED;
            USB::sendText("Radio disabled by config");
        }
        return true;
    }

    switch (setupState) {
        case SetupStates::RESET1 :
                pinMode(RFM69_RST, OUTPUT); // Define the reset pin
                // Run reset sequence
                digitalWrite(RFM69_RST, HIGH);

                setupTimer = millis();

                setupState = SetupStates::RESET2;
                return true;
            break;
        
        case SetupStates::RESET2 :
            if (millis() - setupTimer >= 10){
                digitalWrite(RFM69_RST, LOW);
            }

            if (millis() - setupTimer >= 20){
                setupState = SetupStates::RADIO_INIT;
                USB::sendText("Radio Reset");
            }
            return true;

            break;
        
        case SetupStates::RADIO_INIT :
            if( !radio.init() ) {
                // ErrorHandler::addError(ErrorHandler::radioInitFail);
                USB::sendText("Radio start failed");
                return false;
            }
            radio.attachTimedInterrupt();

            setupState = SetupStates::SET_CONFIG;
            return true;
            break;

        case SetupStates::SET_CONFIG : {
                if (!applyConfig()){
                    // ErrorHandler::addError(ErrorHandler::radioFreqSetFail);
                    USB::sendText("failed to set radio freq");
                    return false;
                }

                // Hardware is configured, which is as far as the boot state
                // machine needs to get. Finding the base station is stage 2 and
                // continues in the background from update().
                setupState = SetupStates::COMPLETE;
                lastRxMs = millis(); // Silence is measured from here, not from boot
                return true;
        }
            break;

        default :
            break;
    }

    return false;

}

bool setupComplete() {
    // DISABLED counts as complete: the boot sequence asks this to decide
    // whether it may move on, and a radioless vehicle has nothing to wait for.
    // Use linkConnected() to ask whether traffic is actually possible.
    return setupState == SetupStates::COMPLETE ||
           setupState == SetupStates::DISABLED;
}

bool linkConnected() {
    return linkState == LinkStates::CONNECTED;
}

/**
 * Stage 2 of bring-up: poll for the base station without blocking anything.
 *
 * Sends a connection ping, then re-sends it every LINK_RETRY_MS until the base
 * station answers with the ACK pattern. The vehicle arms and flies regardless of
 * whether this ever succeeds, and a link that drops later is retried from here
 * rather than requiring a reboot.
 */
static void updateLink() {
    // The handshake is opt-out; treat it as already satisfied when skipped so
    // linkConnected() still reports something meaningful to telemetry.
    if (Configs::get().skipRadioHandshake) {
        linkState = LinkStates::CONNECTED;
        return;
    }

    if (linkState == LinkStates::CONNECTED) {
        return;
    }

    // Only the first ping is immediate; after that we retry on a fixed cadence.
    if (linkState == LinkStates::AWAITING_ACK &&
        millis() - lastLinkPingTime < LINK_RETRY_MS) {
        return;
    }

    Message conn{};
    memcpy(conn.textArray, "AFCDrone", 8);
    sendMessage(conn, MessageType::SETUP);

    lastLinkPingTime = millis();
    linkState = LinkStates::AWAITING_ACK;
}

// MARK: Periodic Update
void update() {
    if (!Configs::get().radioEnabled)
        return;

    // Get current time;
    uint32_t now = millis();

    // Only run radio if setup has been completed. 
    if (Radio::setupComplete()) {

        // Detect a stuck transmitter or a module that has reset, note it in
        // the SD log, and reset the module. Nothing below may touch the radio
        // while it is faulted.
        // Debug mode only, so a normal build behaves exactly as before.
        if (Configs::get().debugMode) {
            checkHealth(now);
            if (radioFaulted)
                return;
        }

        // Stage 2: keep looking for the base station. Runs alongside normal
        // traffic and never gates arming or the control loop.
        updateLink();

        // A pong that has finished sending now has its t3.
        serviceTimePong();

        // Check if radio has available packets
        if (radio.available()) {
            uint8_t buffer[RH_RF69_MAX_MESSAGE_LEN];
            uint8_t len = sizeof(buffer);
            // Taken before recv(), which re-arms the receiver: a following
            // packet could otherwise restamp it first.
            const uint32_t rxUs = radio.lastRxUs();

            if( radio.recv(buffer, &len) ) { // Get message from radio
                rxCount++;
                if (rxSilentNoted && Configs::get().debugMode) {
                    radioNote("RADIO RX RESUMED after %lums",
                              static_cast<unsigned long>(now - lastRxMs));
                    rxSilentNoted = false;
                }
                lastRxMs = now;

                int16_t newRssi = radio.lastRssi();

                if (!rollingRssiInitialized) {
                    rollingRssi = static_cast<float>(newRssi);
                    rollingRssiInitialized = true;
                } else {
                    rollingRssi += RSSI_ALPHA *
                                (static_cast<float>(newRssi) - rollingRssi);
                }

                avgRSSI = static_cast<int16_t>(roundf(rollingRssi));
                
                // Save the headers
                uint8_t currentPacketNum = radio.headerId();
                uint8_t messageType = radio.headerFlags();

                // TODO implement packet counting and error checking
                if (currentPacketNum != radioPacketNum + 1){

                }

                // Copy the data from the message
                PacketHeader header = {currentPacketNum, messageType};
                Message msg{};
                if (len != sizeof(msg)) {
                    return;
                }
                memcpy(&msg, buffer, sizeof(msg));

                if (Configs::get().usbRelayEnabled) {
                    USB::radioRelay(msg, static_cast<MessageType>(header.packetType),
                                    header.msgNum, USB::RadioDirection::RECEIVED);
                }

                switch (static_cast<MessageType>(header.packetType))
                {
                case MessageType::SETUP :
                    // The base station answers our connection ping with the ACK
                    // pattern. Accept it whenever it arrives, so a link that
                    // comes back after a dropout reconnects on its own.
                    if (msg.raw == ack.raw &&
                        linkState != LinkStates::CONNECTED) {
                        linkState = LinkStates::CONNECTED;
                        USB::sendText("BaseStation CONNECTED");
                    }
                    break;
                
                case MessageType::COMMAND :
                    handleCommand(msg);
                    break;

                case MessageType::CONFIG :
                    handleConfig(msg);
                    break;
                
                case MessageType::LOG_CONTROL :
                    // Same 8 bytes as the USB LOG_CONTROL minimum: action,
                    // then up to 7 characters of mark label.
                    Logger::command(msg.logControl.action, msg.logControl.label,
                                    strnlen(msg.logControl.label, sizeof(msg.logControl.label)));
                    sendLogStatus();
                    break;

                case MessageType::TIME_PING :
                    handleTimePing(msg, rxUs);
                    break;

                case MessageType::HEARTBEAT :
                    // Feeds the watchdog and applies the requested state. The
                    // request is only acted on when it CHANGES - see
                    // Drone::heartbeat().
                    Drone::heartbeat(msg.heartbeat.state);
                    break;

                default:
                    break;
                }

            }

        }

        // Check if radio is busy. If yes wait
        if (radio.mode() == RHGenericDriver::RHModeTx) return;

        // Check if listen window has been open long enough
        if (now - lastTxTime < RX_WINDOW_MIN) {
            if (radio.mode() != RHGenericDriver::RHModeRx) {
                radio.setModeRx();
            }
            return;
        }

        // Send one message from the outgoing buffer
        DataPacket packet;
        if (txBuffer.size() != 0) {
            packet = txBuffer.pop_front();

            PacketHeader header{ radioPacketNum++, static_cast<uint8_t>(packet.type) };

            uint8_t frame[sizeof(Message)];
            memcpy(frame, &packet.message, sizeof(Message));

            radio.setHeaderId(header.msgNum);
            // Clear all eight bits before setting the type. RadioHead's
            // default clear mask is only the low nibble (0x0F), so once
            // TIME_PONG (16 = 0x10) had been sent, bit 4 stuck and every later
            // packet went out as type + 16: STATUS0 as 17, and so on, which
            // the base station and dashboard do not recognise.
            radio.setHeaderFlags(header.packetType, 0xFF);

            // Nothing else is on the air (mode is not Tx), so the next
            // PacketSent is this packet's.
            if (packet.type == MessageType::TIME_PONG) {
                serviceTimePong(); // Settle the previous pong before tracking this one
                pongInFlight = true;
                pongInFlightSeq = packet.message.timePong.seq;
                pongInFlightRxUs = packet.message.timePong.rxUs;
                pongInFlightTxCount = radio.txDoneCount();
            }

            radio.send(frame, sizeof(frame)); // Non-blocking transmit start
            txStartMs = now;
            txCount++;
            if (Configs::get().usbRelayEnabled) {
                USB::radioRelay(packet.message, packet.type, header.msgNum,
                                USB::RadioDirection::SENT);
            }
            lastTxTime = now;
        }


    }
}

/** Adds message to radio queue */
static void sendMessage(Message data, MessageType type) {
    // Nothing drains the queue while the radio is off, so telemetry pushed
    // from loop() would otherwise wedge the buffer full and inflate txDropped
    // on every frame.
    if (setupState == SetupStates::DISABLED)
        return;

    // Circular_Buffer::push_back() overwrites its oldest entry once the buffer
    // is full, and that is the behaviour we want: telemetry is a stream of
    // snapshots, so the frame being queued now is worth more than the stale one
    // it displaces. Refusing the new packet instead would leave the dashboard
    // reading a queue that only gets older. The loss is counted, not silent.
    if (txBuffer.size() >= TX_SIZE)
        txDropped++;

    txBuffer.push_back({data, type});
}

/**
 * Queue a packet ahead of everything else waiting. For the clock-sync pong,
 * which must not sit behind a telemetry frame and push t3 - t2 past what its
 * 16-bit field holds.
 */
static void sendMessageFirst(Message data, MessageType type) {
    if (setupState == SetupStates::DISABLED)
        return;

    // Full: make room by losing the newest queued packet rather than pushing
    // into a full buffer, whose behaviour at the front is not defined.
    if (txBuffer.size() >= TX_SIZE) {
        txBuffer.pop_back();
        txDropped++;
    }

    txBuffer.push_front({data, type});
}

// MARK: Health monitoring

/** Logger::note() with printf formatting, echoed over USB for bench use. */
static void radioNote(const char* fmt, ...) {
    char text[64]; // Logger::note() keeps at most 64 characters
    va_list args;
    va_start(args, fmt);
    vsnprintf(text, sizeof(text), fmt, args);
    va_end(args);
    Logger::note(text);
    USB::sendText(text);
}

/** Frequency, encryption key and power: everything setup writes after init(). */
static bool applyConfig() {
    if (!radio.setFrequency(RF69_FREQ))
        return false;

    // Encryption key must match the receiver (16 bytes exactly)
    uint8_t key[] = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
                    0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
    radio.setEncryptionKey(key);

    radio.setTxPower(Configs::get().txPowerDbm, true); // 20 dbm , Enable high power antenna.
    // Power range is between 14 and 20dbm.
    // This is the high power variant and we need to enable the high power antenna.

    expectedSignature = readSignature();
    return true;
}

/** FRF MSB/MID/LSB and PA level packed into one word. See expectedSignature. */
static uint32_t readSignature() {
    return (static_cast<uint32_t>(radio.spiRead(RH_RF69_REG_07_FRFMSB)) << 24) |
           (static_cast<uint32_t>(radio.spiRead(RH_RF69_REG_08_FRFMID)) << 16) |
           (static_cast<uint32_t>(radio.spiRead(RH_RF69_REG_09_FRFLSB)) << 8) |
            static_cast<uint32_t>(radio.spiRead(RH_RF69_REG_11_PALEVEL));
}

/**
 * Hardware reset and full reconfiguration. Blocks for about 25 ms, which only
 * delays loop() work; the control loop runs from its timer interrupt.
 */
static bool reinitRadio() {
    detachInterrupt(digitalPinToInterrupt(RFM69_INT));
    digitalWrite(RFM69_RST, HIGH);
    delay(10);
    digitalWrite(RFM69_RST, LOW);
    delay(10);

    // init() puts the module in idle and re-attaches RadioHead's own handler.
    if (!radio.init())
        return false;
    radio.attachTimedInterrupt();
    if (!applyConfig())
        return false;

    // Whatever was on the air never finished; its t3 will never arrive.
    pongInFlight = false;
    lastTxTime = millis();
    return true;
}

/**
 * Runs every loop() pass while the radio is set up AND Configs debugMode is
 * on; with debug mode off none of this monitoring or recovery runs.
 *
 * - A transmission that outlives TX_TIMEOUT_MS: read the module's state and
 *   note why PacketSent never reached us, then reset the module.
 * - Once a second: read back the registers we configured. A mismatch means the
 *   module reset itself (power dip) without us being told.
 * - Notes when reception goes silent and when it comes back, and a summary
 *   every SUMMARY_INTERVAL_MS.
 *
 * Diagnosis of a stuck transmit, in the order it is checked:
 *   NO SPI       RegVersion is not 0x24: module unpowered, dead, or SPI wiring.
 *   CFG LOST     Module answers but frequency/power are back to defaults: it
 *                reset mid-flight, most likely a supply brownout.
 *   IRQ MISSED   PacketSent is set and DIO0 is high at pin 40, but the ISR
 *                never ran: the rising edge was lost.
 *   DIO0 LOW     PacketSent is set but pin 40 reads low: DIO0 not reaching the
 *                Teensy (wiring) or mapped to another event.
 *   LEFT TX      Module is no longer in TX and never set PacketSent.
 *   STILL TX     Module still in TX with nothing sent: PA/supply problem.
 */
static void checkHealth(uint32_t now) {
    // Already broken: retry the reset at a fixed cadence until it takes.
    if (radioFaulted) {
        if (now - lastReinitMs < REINIT_RETRY_MS)
            return;
        lastReinitMs = now;
        if (reinitRadio()) {
            radioFaulted = false;
            reinits++;
            radioNote("RADIO REINIT OK #%u", reinits);
        } else {
            radioNote("RADIO REINIT FAILED v=%02X",
                      radio.spiRead(RH_RF69_REG_10_VERSION));
        }
        return;
    }

    bool fault = false;

    if (radio.mode() == RHGenericDriver::RHModeTx && now - txStartMs > TX_TIMEOUT_MS) {
        txTimeouts++;
        const uint8_t version = radio.spiRead(RH_RF69_REG_10_VERSION);
        const uint8_t opMode = radio.spiRead(RH_RF69_REG_01_OPMODE);
        const uint8_t irq1 = radio.spiRead(RH_RF69_REG_27_IRQFLAGS1);
        const uint8_t irq2 = radio.spiRead(RH_RF69_REG_28_IRQFLAGS2);
        const uint8_t dioMap = radio.spiRead(RH_RF69_REG_25_DIOMAPPING1);
        const int dio0 = digitalRead(RFM69_INT);
        const uint32_t signature = readSignature();

        radioNote("RADIO TX STUCK %lums op=%02X i1=%02X i2=%02X map=%02X dio0=%d",
                  static_cast<unsigned long>(now - txStartMs), opMode, irq1, irq2,
                  dioMap, dio0);

        const char* cause;
        if (version != RFM69_VERSION) {
            cause = "NO SPI";
        } else if (signature != expectedSignature) {
            cause = "CFG LOST";
            configLosses++;
        } else if ((irq2 & RH_RF69_IRQFLAGS2_PACKETSENT) && dio0) {
            cause = "IRQ MISSED";
        } else if (irq2 & RH_RF69_IRQFLAGS2_PACKETSENT) {
            cause = "DIO0 LOW";
        } else if ((opMode & RH_RF69_OPMODE_MODE) != RH_RF69_OPMODE_MODE_TX) {
            cause = "LEFT TX";
        } else {
            cause = "STILL TX";
        }
        radioNote("RADIO DIAG %s #%u v=%02X sig=%08lX/%08lX mV=%lu", cause, txTimeouts,
                  version, static_cast<unsigned long>(signature),
                  static_cast<unsigned long>(expectedSignature),
                  static_cast<unsigned long>(Battery::getVoltage() * 1000.0f));
        fault = true;
    } else if (now - lastHealthMs >= HEALTH_INTERVAL_MS) {
        lastHealthMs = now;
        const uint8_t version = radio.spiRead(RH_RF69_REG_10_VERSION);
        const uint32_t signature = readSignature();
        if (version != RFM69_VERSION || signature != expectedSignature) {
            configLosses++;
            radioNote("RADIO CFG LOST #%u v=%02X sig=%08lX/%08lX mV=%lu", configLosses,
                      version, static_cast<unsigned long>(signature),
                      static_cast<unsigned long>(expectedSignature),
                      static_cast<unsigned long>(Battery::getVoltage() * 1000.0f));
            fault = true;
        }
    }

    if (fault) {
        radioFaulted = true;
        lastReinitMs = now - REINIT_RETRY_MS; // First reset attempt right away
        checkHealth(now);
        return;
    }

    if (!rxSilentNoted && now - lastRxMs >= RX_SILENT_MS) {
        rxSilentNoted = true;
        radioNote("RADIO RX SILENT %lums mode=%d q=%u",
                  static_cast<unsigned long>(now - lastRxMs),
                  static_cast<int>(radio.mode()), txBuffer.size());
    }

    if (now - lastSummaryMs >= SUMMARY_INTERVAL_MS) {
        lastSummaryMs = now;
        radioNote("RADIO tx=%lu rx=%lu q=%u dr=%u rssi=%d mV=%lu",
                  static_cast<unsigned long>(txCount), static_cast<unsigned long>(rxCount),
                  txBuffer.size(), txDropped, avgRSSI,
                  static_cast<unsigned long>(Battery::getVoltage() * 1000.0f));
    }
}

// MARK: Clock sync

/**
 * Answer a base-station TIME_PING with t2, and the t3 of the previous pong.
 *
 * @param rxUs micros() at the ping's PayloadReady interrupt.
 */
static void handleTimePing(Message msg, uint32_t rxUs) {
    Message reply{};
    reply.timePong.seq = msg.timePing.seq;
    reply.timePong.rxUs = rxUs;
    reply.timePong.prevSeq = prevPongSeq;
    reply.timePong.prevTxMinusRx = havePrevPong ? prevPongTxMinusRx : TIME_PONG_NO_PREV;

    sendMessageFirst(reply, MessageType::TIME_PONG);
}

/** Once the pong in flight has gone out, record its t3. */
static void serviceTimePong() {
    if (!pongInFlight || radio.txDoneCount() == pongInFlightTxCount)
        return;

    pongInFlight = false;
    const uint32_t txUs = radio.lastTxDoneUs();
    const uint32_t delta = txUs - pongInFlightRxUs;

    havePrevPong = true;
    prevPongSeq = pongInFlightSeq;
    prevPongTxMinusRx = delta < TIME_PONG_NO_PREV ? static_cast<uint16_t>(delta)
                                                  : TIME_PONG_NO_PREV;

    Logger::TimeSyncRecord rec{};
    rec.seq = pongInFlightSeq;
    rec.rxUs = pongInFlightRxUs;
    rec.txUs = txUs;
    Logger::recordTimeSync(rec);
}

// MARK: Status Senders

void sendStatus0(const Drone::Telemetry_t& t) {
    Message msg{};

    msg.status0.loopTimeAvg = t.loopTimeAvg;
    msg.status0.loopTimeMax = t.loopTimeMax;
    msg.status0.RunTime = t.runtimeSec;
    msg.status0.currentMode = (uint8_t) t.state;
    // Watchdog state is owned by loop() context, not the control tick, so it is
    // read live here rather than coming from the snapshot - same as RSSI and
    // battery voltage in the other status frames.
    msg.status0.watchDog = packWatchdogFlags(Drone::getFlightWatchdogStatus(),
                                             Drone::getWatchdogTripped());

    sendMessage( msg, MessageType::STATUS0);
}

void sendStatus1(const Drone::Telemetry_t& t) {
    Message msg{};

    msg.status1.gimbalPitchNorm = t.gimbalPitch;
    msg.status1.gimbalYawNorm = t.gimbalYaw;
    msg.status1.topServoSet = t.topServoSet;
    msg.status1.bottomServoSet = t.bottomServoSet;

    sendMessage(msg, MessageType::STATUS1);
}

void sendStatus2(const Drone::Telemetry_t& t) {
    Message msg{};
    
    msg.status2.bottomMotorSet = t.bottomMotorSet;
    msg.status2.topMotorSet = t.topMotorSet;
    msg.status2.voltage = floatToFixedU(Battery::getVoltage(), RADIO_VOLTAGE_SCALE);
    // RSSI is owned by loop() context, not the control tick, so it is read
    // live rather than coming from the snapshot.
    msg.status2.rssi = avgRSSI;

    sendMessage(msg, MessageType::STATUS2);

}

void sendStatus3(const Drone::Telemetry_t& t) {
    Message msg{};

    msg.status3.qR = floatToFixed(t.qR, RADIO_QUAT_SCALE);
    msg.status3.qI = floatToFixed(t.qI, RADIO_QUAT_SCALE);
    msg.status3.qJ = floatToFixed(t.qJ, RADIO_QUAT_SCALE);
    msg.status3.qK = floatToFixed(t.qK, RADIO_QUAT_SCALE);

    sendMessage(msg, MessageType::STATUS3);
}

void sendStatus4(const Drone::Telemetry_t& t) {
    Message msg{};

    msg.status4.accelX = floatToFixed(t.accelX, RADIO_ACCEL_SCALE);
    msg.status4.accelY = floatToFixed(t.accelY, RADIO_ACCEL_SCALE);
    msg.status4.accelZ = floatToFixed(t.accelZ, RADIO_ACCEL_SCALE);
    msg.status4.empty = 0;

    sendMessage(msg, MessageType::STATUS4);

}

void sendStatus5(const Drone::Telemetry_t& t) {
    Message msg{};

    msg.status5.velX = floatToFixed(t.velX, RADIO_VEL_SCALE);
    msg.status5.velY = floatToFixed(t.velY, RADIO_VEL_SCALE);
    msg.status5.velZ = floatToFixed(t.velZ, RADIO_VEL_SCALE);
    msg.status5.empty = 0;

    sendMessage(msg, MessageType::STATUS5);

}

void sendStatus6(const Drone::Telemetry_t& t) {
    Message msg{};

    msg.status6.posX = floatToFixed(t.posX, RADIO_POS_SCALE);
    msg.status6.posY = floatToFixed(t.posY, RADIO_POS_SCALE);
    msg.status6.posZ = floatToFixed(t.posZ, RADIO_POS_SCALE);
    msg.status6.empty = 0;

    sendMessage(msg, MessageType::STATUS6);
}

// MARK: Log status

void sendLogStatus() {
    Logger::Status status;
    Logger::getStatus(status);

    const uint8_t flags =
        (status.fileOpen ? LOG_FLAG_FILE_OPEN : 0) |
        (status.haveFile ? LOG_FLAG_HAVE_FILE : 0) |
        (status.cardUnmountable ? LOG_FLAG_CARD_UNMOUNTABLE : 0) |
        (status.slowFilesystem ? LOG_FLAG_SLOW_FILESYSTEM : 0) |
        (status.cardRemoved ? LOG_FLAG_CARD_REMOVED : 0);

    Message msg{};
    msg.logStatus0.state = static_cast<uint8_t>(status.state);
    msg.logStatus0.flags = flags;
    msg.logStatus0.fileIndex = status.fileIndex;
    msg.logStatus0.fileKiB = status.fileBytes / 1024;
    sendMessage(msg, MessageType::LOG_STATUS0);

    msg = Message{};
    msg.logStatus1.freeKiB = static_cast<uint32_t>(min(status.freeBytes / 1024,
                                                       static_cast<uint64_t>(UINT32_MAX)));
    msg.logStatus1.minutesRemaining = static_cast<uint16_t>(min(status.secondsRemaining / 60,
                                                               static_cast<uint32_t>(UINT16_MAX)));
    msg.logStatus1.cardGiB = static_cast<uint16_t>(min(status.cardBytes >> 30,
                                                       static_cast<uint64_t>(UINT16_MAX)));
    sendMessage(msg, MessageType::LOG_STATUS1);

    msg = Message{};
    msg.logStatus2.dropped = static_cast<uint16_t>(min(status.dropped, static_cast<uint32_t>(UINT16_MAX)));
    msg.logStatus2.writeErrors = static_cast<uint8_t>(min(status.writeErrors, static_cast<uint32_t>(UINT8_MAX)));
    msg.logStatus2.bufferPeakPct = status.bufferBytes == 0 ? 0 : static_cast<uint8_t>(
        static_cast<uint64_t>(status.highWaterBytes) * 100 / status.bufferBytes);
    msg.logStatus2.commandCount = status.commandCount;
    msg.logStatus2.commandResult = static_cast<uint8_t>(status.commandResult);
    msg.logStatus2.filesRecycled = static_cast<uint8_t>(min(status.filesRecycled, static_cast<uint16_t>(UINT8_MAX)));
    msg.logStatus2.marks = static_cast<uint8_t>(status.marks);
    sendMessage(msg, MessageType::LOG_STATUS2);
}

// MARK: Message Handlers

/**
 * Handle incoming flight commands from the base station. 
 */
static void handleCommand(Message msg) {

    Drone::Target_t target;
    target.gimbalX = msg.command.gimbalX;
    target.gimbalY = msg.command.gimbalY;
    target.bottomMotor = msg.command.bottomMotor;
    target.topMotor = msg.command.topMotor;

    Drone::setTarget(target);

}

static void handleConfig(Message msg) {
    Message response{};
    
    if (msg.config.version != Configs::CONFIG_VERSION){
        response.config.version = Configs::CONFIG_VERSION;
        response.config.state.result = Configs::ConfigResult::UNKNOWN_VERSION;
        response.config.configKey = msg.config.configKey;
        sendMessage(response, MessageType::CONFIG);
        return;
    }

    switch (msg.config.state.operation)
    {
    case Configs::ConfigOp::READ :
        response.config.version = Configs::CONFIG_VERSION;
        response.config.configKey = msg.config.configKey;
        response.config.value = Configs::read(msg.config.configKey,
                                            response.config.state.result);
        sendMessage(response, MessageType::CONFIG);
        break;
    case Configs::ConfigOp::SET :
        response.config.version = Configs::CONFIG_VERSION;
        response.config.configKey = msg.config.configKey;
        response.config.state.result =
            Configs::set(msg.config.configKey, msg.config.value);
        sendMessage(response, MessageType::CONFIG);
        break;
    default:
        response.config.version = Configs::CONFIG_VERSION;
        response.config.configKey = (Configs::ConfigKey) -1;
        response.config.state.result = Configs::ConfigResult::UNKNOWN_OP;
        sendMessage(response, MessageType::CONFIG);
        break;
    }

}

static void handleSetup(Message msg) {


}

// MARK: Radio helpers
[[maybe_unused]]
static bool getMessage(uint8_t (&buffer)[RH_RF69_MAX_MESSAGE_LEN]
                        , uint8_t& bufferLength ) {

    // If radio has no message return false
    if(!radio.available()) {return false;}

    // If the message was valid then put it in the given buffer
    if (!radio.recv(buffer, &bufferLength)) {return false;}

    // Message recieved successfully
    return true;

}

} // namespace Radio
