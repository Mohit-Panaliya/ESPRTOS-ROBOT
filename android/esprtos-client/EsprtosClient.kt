package com.esprtos.client

/**
 * ESPRTOS Android client reference implementation.
 *
 * Responsibility split: the ESP32-S3 firmware owns the device profile
 * (body, parts, limits, battery — persisted in NVS) and all safety
 * enforcement; THIS Android layer owns application logic — it reads the
 * device descriptor, adapts its UI to the fitted hardware, pushes runtime
 * configuration, and drives missions/policies. The wire protocol is the
 * byte-stream line protocol in docs/PROTOCOL.md (identical over USB
 * serial, native USB-CDC and BLE), proven by the C host-sim phone in
 * firmware/host_sim/mission_sim.c, whose handshake this mirrors:
 * f -> d -> k<runtime config> -> mteleop -> c/a... at >=10 Hz.
 *
 * Status: reference source, not yet compiled (no Android SDK on the dev
 * PC). Wire `sendLine` to your transport (see android/README.md).
 */
data class DeviceDescriptor(
    val name: String = "",
    val deviceId: String = "",
    val body: String = "",               // bench | rover_only | rover_arm | arm_only
    val version: Int = 0,
    val parts: Set<String> = emptySet(), // v,i,s,b,wf,lf,arm5,grip,encfb0/1
    val batteryCells: Int = 3,
    val joints: Int = 0,
    val encoderFeedback: Boolean = false,
) {
    val hasArm: Boolean get() = joints > 0 && parts.contains("arm5")
    val hasSonar: Boolean get() = parts.contains("s")
    val hasEncoders: Boolean get() = parts.contains("wf")
}

object EsprtosProtocol {

    fun drive(left: Int, right: Int): String = "c${left.coerceIn(-255, 255)},${right.coerceIn(-255, 255)}"

    /** joints in tenths of a degree; gripper 0=open .. 1000=closed */
    fun arm(j1: Int, j2: Int, j3: Int, j4: Int, grip: Int): String =
        "a$j1,$j2,$j3,$j4,${grip.coerceIn(0, 1000)}"

    fun setConfig(key: String, value: Int): String = "k$key=$value"
    fun getConfig(key: String): String = "g$key"
    const val GET_ALL_CONFIG = "g"
    const val DESCRIPTOR = "d"
    const val FEATURES = "f"
    const val TELEOP = "mteleop"
    const val RECORD = "mrecord"
    const val AUTOPILOT = "mauto"
    const val STOP = "mstop"

    fun parseFeatures(line: String): Set<String> {
        if (!line.startsWith("fESPRTOS_V1:")) return emptySet()
        return line.removePrefix("fESPRTOS_V1:").split(":").filter { it.isNotEmpty() }.toSet()
    }

    fun parseDescriptor(lines: List<String>): DeviceDescriptor {
        var name = ""; var id = ""; var body = ""; var ver = 0
        var parts = emptySet<String>(); var cells = 3; var joints = 0; var fb = false
        for (line in lines) {
            when {
                line.startsWith("dname=") -> name = line.removePrefix("dname=")
                line.startsWith("did=") -> id = line.removePrefix("did=")
                line.startsWith("dbody=") -> body = line.removePrefix("dbody=")
                line.startsWith("dver=") -> ver = line.removePrefix("dver=").toIntOrNull() ?: 0
                line.startsWith("dparts=") ->
                    parts = line.removePrefix("dparts=").split(",").filter { it.isNotEmpty() }.toSet()
                line.startsWith("dbatt=") ->
                    cells = line.removePrefix("dbatt=").trimEnd('S').toIntOrNull() ?: 3
                line.startsWith("djoints=") -> joints = line.removePrefix("djoints=").toIntOrNull() ?: 0
            }
        }
        fb = parts.contains("encfb1")
        return DeviceDescriptor(name, id, body, ver, parts, cells, joints, fb)
    }
}

/**
 * App-side logic owner. Feed every received line to [onLine]; send via the
 * transport callback (USB serial / BLE). Call [drive]/[arm] at >=10 Hz
 * while moving so the firmware heartbeat watchdog stays fed.
 */
class EsprtosClient(private val sendLine: (String) -> Unit) {
    var device: DeviceDescriptor? = null
        private set
    var features: Set<String> = emptySet()
        private set
    private val descriptorBuffer = mutableListOf<String>()

    /** Handshake: ask who the device is, then dump its runtime config. */
    fun connect() {
        sendLine(EsprtosProtocol.FEATURES)
        sendLine(EsprtosProtocol.DESCRIPTOR)
        sendLine(EsprtosProtocol.GET_ALL_CONFIG)
    }

    fun onLine(line: String) {
        when {
            line.startsWith("d") -> {
                descriptorBuffer.add(line)
                if (line.startsWith("djoints=")) {
                    device = EsprtosProtocol.parseDescriptor(descriptorBuffer)
                    descriptorBuffer.clear()
                }
            }
            line.startsWith("fESPRTOS") -> features = EsprtosProtocol.parseFeatures(line)
            // v/w/s/j/k telemetry lines are delivered to the UI layer by the app.
        }
    }

    /** Push the battery configuration matching the descriptor (3S shown). */
    fun applyBatteryConfig(cells: Int) {
        sendLine(EsprtosProtocol.setConfig("battcells", cells))
        // Firmware recomputes voltwarn/voltslow/voltfault from battcells.
    }

    fun setConfig(key: String, value: Int) = sendLine(EsprtosProtocol.setConfig(key, value))

    fun drive(left: Int, right: Int) {
        if (device != null) sendLine(EsprtosProtocol.drive(left, right))
    }

    fun arm(j1: Int, j2: Int, j3: Int, j4: Int, grip: Int) {
        if (device?.hasArm == true) sendLine(EsprtosProtocol.arm(j1, j2, j3, j4, grip))
    }
}
