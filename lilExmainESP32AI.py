# main.py
# ============================================================
# LilEx5 Main Demonstration Program
#
# Sensors:
#   BME280
#   ADS1115
#   BMI323
#   AGS10
#   QMC6309
#   VCNL36821S
#
# Communication:
#   E70-433MT14S
#   ESP32-CAM AI
#
# Display:
#   OLED
#
# Buttons:
#   PB1 = Previous state
#   PB2 = Next mode / E70 transmit
#   PB3 = Next state
#
# ESP32-CAM:
#   UART1
#   GP8 = TX
#   GP9 = RX
#
# AI packet:
#   AI,0,black,93.2
#   AI,1,white,87.5
#   AI,2,red,91.4
#
# AI mapping:
#   Class 0 -> LED1
#   Class 1 -> LED2
#   Class 2 -> LED3
# ============================================================


from machine import I2C, Pin, PWM

import utime


# ============================================================
# CONFIG
# ============================================================

from config import *


# ============================================================
# OLED
# ============================================================

from SSD1306 import SSD1306_I2C


# ============================================================
# SENSOR LIBRARIES
# ============================================================

from BME280 import (
    BME280,
    BME280Constants,
    I2CConfig
)


from ADS1115 import ADS1115


from BMI323 import (
    BMI323,
    ACC_ODR_100HZ,
    ACC_RANGE_2G,
    ACC_MODE_NORMAL
)


from BMI323 import (
    GYR_RANGE_2000DPS,
    GYR_MODE_NORMAL
)


from AGS10 import AGS10


from QMC6309 import QMC6309


from VCNL36821S import VCNL36821S


# ============================================================
# DISPLAY
# ============================================================

from display_core import (
    UnifiedDisplay,
    OLED_WIDTH,
    OLED_HEIGHT
)


# ============================================================
# SENSOR ADAPTERS
# ============================================================

from adapter import (
    make_bme280_fields,
    make_ads1115_fields,
    make_bmi323_accel_fields,
    make_bmi323_gyro_fields,
    make_ags10_fields,
    make_qmc6309_fields,
    make_vcnl36821s_fields
)


# ============================================================
# E70
# ============================================================

from e70_micropython import E70Module


# ============================================================
# ESP32-CAM AI
# ============================================================

from esp32_ai import ESP32AI


# ============================================================
# NON-BLOCKING TIMER
# ============================================================

class Timer:

    def __init__(self):

        self.start_time = 0

        self.duration = 0

        self.active = False


    def start(
        self,
        duration_ms
    ):

        self.start_time = (
            utime.ticks_ms()
        )

        self.duration = (
            duration_ms
        )

        self.active = True


    def is_expired(self):

        if not self.active:

            return False


        if utime.ticks_diff(

            utime.ticks_ms(),

            self.start_time

        ) >= self.duration:

            self.active = False

            return True


        return False


    def is_active(self):

        return self.active


    def stop(self):

        self.active = False


# ============================================================
# DEBOUNCED BUTTON
# ============================================================

class DebouncedButton:

    def __init__(
        self,
        pin_num,
        debounce_ms=10
    ):

        self.pin = Pin(
            pin_num,
            Pin.IN
        )

        self.debounce_ms = (
            debounce_ms
        )

        self.last_press_time = 0

        self.last_state = (
            self.pin.value()
        )


    def is_pressed(self):

        current_state = (
            self.pin.value()
        )

        current_time = (
            utime.ticks_ms()
        )


        # ----------------------------------------------------
        # Falling edge
        # ----------------------------------------------------

        if (

            current_state == 0

            and

            self.last_state == 1

        ):

            if utime.ticks_diff(

                current_time,

                self.last_press_time

            ) > self.debounce_ms:

                self.last_press_time = (
                    current_time
                )

                self.last_state = (
                    current_state
                )

                return True


        self.last_state = (
            current_state
        )


        return False


# ============================================================
# SLIDE SWITCH
# ============================================================

class SlideSwitch:

    def __init__(
        self,
        pin_num
    ):

        self.pin = Pin(
            pin_num,
            Pin.IN
        )


    def get_state(self):

        return self.pin.value()


# ============================================================
# SENSOR INITIALIZATION
# ============================================================

def safe_init_sensor(
    sensor_name,
    init_func
):

    try:

        sensor = init_func()


        print(
            "[OK] %s initialized successfully"
            % sensor_name
        )


        return sensor, True


    except Exception as e:

        print(
            "[ERROR] %s failed to initialize: %s"
            %
            (
                sensor_name,
                str(e)
            )
        )


        return None, False


# ============================================================
# STATE MACHINE
# ============================================================

class StateMachine:

    def __init__(

        self,

        display,

        sensor_fields,

        e70_module,

        enabled_sensors,

        ai_controller=None,

        buzzer_pin=None

    ):

        self.display = display

        self.sensor_fields = sensor_fields

        self.e70_module = e70_module

        self.enabled_sensors = (
            enabled_sensors
        )


        # ----------------------------------------------------
        # ESP32 AI
        # ----------------------------------------------------

        self.ai_controller = (
            ai_controller
        )


        # ----------------------------------------------------
        # Buzzer
        # ----------------------------------------------------

        self.buzzer = None

        self.buzzer_timer = Timer()


        if buzzer_pin is not None:

            self.buzzer = PWM(
                Pin(buzzer_pin)
            )

            self.buzzer.freq(
                2000
            )

            self.buzzer.duty_u16(
                0
            )


        # ----------------------------------------------------
        # Build states
        # ----------------------------------------------------

        self.states = (
            self._build_states()
        )


        self.current_state = 0

        self.current_mode = 0


        # ----------------------------------------------------
        # E70 status
        # ----------------------------------------------------

        self.e70_last_rx = (
            "Waiting..."
        )

        self.e70_rx_count = 0

        self.e70_tx_count = 0


    # ========================================================
    # BUILD STATES
    # ========================================================

    def _build_states(self):

        states = []


        # ----------------------------------------------------
        # BME280
        # ----------------------------------------------------

        if self.enabled_sensors.get(
            "bme"
        ):

            states.append(

                (
                    "BME280",

                    self.sensor_fields[
                        "bme"
                    ],

                    [

                        (
                            "numerical",
                            self.sensor_fields[
                                "bme"
                            ]
                        ),

                        (
                            "graph",
                            0
                        ),

                        (
                            "graph",
                            1
                        ),

                        (
                            "graph",
                            2
                        ),

                    ]

                )

            )


        # ----------------------------------------------------
        # ADS1115
        # ----------------------------------------------------

        if self.enabled_sensors.get(
            "ads"
        ):

            states.append(

                (
                    "ADS1115",

                    self.sensor_fields[
                        "ads"
                    ],

                    [

                        (
                            "numerical",
                            self.sensor_fields[
                                "ads"
                            ]
                        ),

                        (
                            "graph",
                            0
                        ),

                        (
                            "graph",
                            1
                        ),

                        (
                            "graph",
                            2
                        ),

                        (
                            "graph",
                            3
                        ),

                    ]

                )

            )


        # ----------------------------------------------------
        # BMI323
        # ----------------------------------------------------

        if self.enabled_sensors.get(
            "bmi"
        ):

            states.append(

                (
                    "BMI323",

                    None,

                    [

                        (
                            "numerical",
                            self.sensor_fields[
                                "mpu_accel"
                            ]
                        ),

                        (
                            "numerical",
                            self.sensor_fields[
                                "mpu_gyro"
                            ]
                        ),

                        (
                            "multi_graph",

                            (
                                self.sensor_fields[
                                    "mpu_accel"
                                ],

                                [0, 1, 2]
                            )

                        ),

                        (
                            "multi_graph",

                            (
                                self.sensor_fields[
                                    "mpu_gyro"
                                ],

                                [0, 1, 2]
                            )

                        ),

                    ]

                )

            )


        # ----------------------------------------------------
        # AGS10
        # ----------------------------------------------------

        if self.enabled_sensors.get(
            "ags10"
        ):

            states.append(

                (
                    "AGS10",

                    self.sensor_fields[
                        "tvoc"
                    ],

                    [

                        (
                            "numerical",
                            self.sensor_fields[
                                "tvoc"
                            ]
                        ),

                        (
                            "graph",
                            0
                        ),

                    ]

                )

            )


        # ----------------------------------------------------
        # QMC6309
        # ----------------------------------------------------

        if self.enabled_sensors.get(
            "qmc"
        ):

            states.append(

                (
                    "QMC6309",

                    self.sensor_fields[
                        "magnet"
                    ],

                    [

                        (
                            "numerical",
                            self.sensor_fields[
                                "magnet"
                            ]
                        ),

                        (
                            "multi_graph",

                            (
                                self.sensor_fields[
                                    "magnet"
                                ],

                                [0, 1, 2]
                            )

                        ),

                    ]

                )

            )


        # ----------------------------------------------------
        # VCNL36821S
        # ----------------------------------------------------

        if self.enabled_sensors.get(
            "vcnl"
        ):

            states.append(

                (
                    "VCNL36821S",

                    self.sensor_fields[
                        "prox"
                    ],

                    [

                        (
                            "numerical",
                            self.sensor_fields[
                                "prox"
                            ]
                        ),

                        (
                            "graph",
                            0
                        ),

                    ]

                )

            )


        # ----------------------------------------------------
        # E70
        # ----------------------------------------------------

        states.append(

            (
                "E70 Transceiver",

                None,

                [

                    (
                        "e70_transmit",
                        None
                    ),

                    (
                        "e70_receive",
                        None
                    ),

                ]

            )

        )


        # ----------------------------------------------------
        # ESP32-CAM AI
        # ----------------------------------------------------

        if self.ai_controller is not None:

            states.append(

                (
                    "ESP32-CAM AI",

                    None,

                    [

                        (
                            "esp32_ai",
                            None
                        ),

                    ]

                )

            )


        return states


    # ========================================================
    # NEXT STATE
    # ========================================================

    def next_state(self):

        if len(self.states) > 0:

            self.current_state = (

                self.current_state + 1

            ) % len(self.states)


            self.current_mode = 0


    # ========================================================
    # PREVIOUS STATE
    # ========================================================

    def prev_state(self):

        if len(self.states) > 0:

            self.current_state = (

                self.current_state - 1

            ) % len(self.states)


            self.current_mode = 0


    # ========================================================
    # NEXT MODE
    # ========================================================

    def next_mode(self):

        if len(self.states) > 0:

            state_modes = (

                self.states[
                    self.current_state
                ][2]
            )


            self.current_mode = (

                self.current_mode + 1

            ) % len(state_modes)


    # ========================================================
    # UPDATE
    # ========================================================

    def update(self):

        if self.buzzer_timer.is_expired():

            if self.buzzer is not None:

                self.buzzer.duty_u16(
                    0
                )


    # ========================================================
    # RENDER
    # ========================================================

    def render(
        self,
        slide_switch_state=None
    ):

        if len(self.states) == 0:

            return


        state_name, _, modes = (

            self.states[
                self.current_state
            ]

        )


        render_type, field_data = (

            modes[
                self.current_mode
            ]

        )


        # ----------------------------------------------------
        # Numerical
        # ----------------------------------------------------

        if render_type == "numerical":

            self.display.render_numerical(
                field_data
            )


        # ----------------------------------------------------
        # Graph
        # ----------------------------------------------------

        elif render_type == "graph":

            if isinstance(
                field_data,
                tuple
            ):

                fields_list, field_idx = (
                    field_data
                )


                self.display.render_graph(
                    fields_list[field_idx]
                )


            else:

                fields = (

                    self.states[
                        self.current_state
                    ][1]

                )


                self.display.render_graph(
                    fields[field_data]
                )


        # ----------------------------------------------------
        # Multi graph
        # ----------------------------------------------------

        elif render_type == "multi_graph":

            fields_list, channel_indices = (
                field_data
            )


            self.display.render_multi_graph(

                fields_list[0],

                channel_indices

            )


        # ----------------------------------------------------
        # E70
        # ----------------------------------------------------

        elif render_type == "e70_transmit":

            self._render_e70_transmit()


        elif render_type == "e70_receive":

            self._render_e70_receive()


        # ----------------------------------------------------
        # ESP32 AI
        # ----------------------------------------------------

        elif render_type == "esp32_ai":

            self._render_esp32_ai()


    # ========================================================
    # ESP32 AI OLED
    # ========================================================

    def _render_esp32_ai(self):

        self.display.oled.fill(0)


        self.display.oled.text(
            "ESP32 AI",
            0,
            0
        )


        # ----------------------------------------------------
        # No AI result yet
        # ----------------------------------------------------

        if (
            self.ai_controller is None
            or
            not self.ai_controller.has_result()
        ):

            self.display.oled.text(
                "Waiting...",
                0,
                20
            )

            self.display.oled.text(
                "ESP32-CAM",
                0,
                40
            )

            self.display.oled.show()

            return


        # ----------------------------------------------------
        # Get result
        # ----------------------------------------------------

        class_index = (
            self.ai_controller.get_class()
        )


        label = (
            self.ai_controller.get_label()
        )


        confidence = (
            self.ai_controller.get_confidence()
        )


        # ----------------------------------------------------
        # Class
        # ----------------------------------------------------

        self.display.oled.text(

            "Class: %d"
            % class_index,

            0,
            16

        )


        # ----------------------------------------------------
        # Label
        # ----------------------------------------------------

        label_text = (
            str(label)[:16]
        )


        self.display.oled.text(

            label_text,

            0,

            32

        )


        # ----------------------------------------------------
        # Confidence
        # ----------------------------------------------------

        self.display.oled.text(

            "Conf: %.1f%%"
            % confidence,

            0,
            48

        )


        # ----------------------------------------------------
        # LED status
        # ----------------------------------------------------

        if confidence < self.ai_controller.min_confidence:

            self.display.oled.text(
                "Low confidence",
                0,
                56
            )

        elif class_index == 0:

            self.display.oled.text(
                "LED1 ON",
                0,
                56
            )

        elif class_index == 1:

            self.display.oled.text(
                "LED2 ON",
                0,
                56
            )

        elif class_index == 2:

            self.display.oled.text(
                "LED3 ON",
                0,
                56
            )

        else:

            self.display.oled.text(
                "No LED",
                0,
                56
            )


        self.display.oled.show()


    # ========================================================
    # E70 TRANSMIT DISPLAY
    # ========================================================

    def _render_e70_transmit(self):

        self.display.oled.fill(0)


        self.display.oled.text(
            "E70 TRANSMITTER",
            0,
            0
        )


        self.display.oled.text(

            "TX Count: %d"
            % self.e70_tx_count,

            0,
            20

        )


        self.display.oled.text(
            "PB2: Send Test",
            0,
            40
        )


        self.display.oled.text(
            "Switch: RX/TX",
            0,
            56
        )


        self.display.oled.show()


    # ========================================================
    # E70 RECEIVE DISPLAY
    # ========================================================

    def _render_e70_receive(self):

        self.display.oled.fill(0)


        self.display.oled.text(
            "E70 RECEIVER",
            0,
            0
        )


        self.display.oled.text(

            "RX Count: %d"
            % self.e70_rx_count,

            0,
            20

        )


        last_msg = str(
            self.e70_last_rx
        )[:16]


        self.display.oled.text(

            "Last: %s"
            % last_msg,

            0,
            40

        )


        self.display.oled.text(
            "Waiting...",
            0,
            56
        )


        self.display.oled.show()


    # ========================================================
    # E70 TRANSMIT
    # ========================================================

    def e70_transmit(
        self,
        message
    ):

        if self.e70_module.send(
            message
        ):

            self.e70_tx_count += 1

            return True


        return False


    # ========================================================
    # E70 RECEIVE
    # ========================================================

    def e70_receive_check(self):

        if self.e70_module.available():

            message = (
                self.e70_module.receive(
                    timeout_ms=500
                )
            )


            if message:

                self.e70_last_rx = (
                    message
                )


                self.e70_rx_count += 1


                self.ring_buzzer(
                    duration_ms=200
                )


                return True


        return False


    # ========================================================
    # BUZZER
    # ========================================================

    def ring_buzzer(
        self,
        duration_ms=200
    ):

        if self.buzzer is not None:

            self.buzzer.duty_u16(
                32768
            )


            self.buzzer_timer.start(
                duration_ms
            )


# ============================================================
# MAIN
# ============================================================

def main():

    print(
        "\n" + "=" * 60
    )


    print(
        "LILEX SYSTEM INITIALIZATION"
    )


    print(
        "=" * 60 + "\n"
    )


    # ========================================================
    # I2C
    # ========================================================

    print(
        "Initializing I2C..."
    )


    i2c = I2C(

        I2C_CH,

        scl=Pin(
            I2C_SCL
        ),

        sda=Pin(
            I2C_SDA
        ),

        freq=I2C_FREQ

    )


    print(
        "[OK] I2C initialized\n"
    )


    # ========================================================
    # OLED
    # ========================================================

    print(
        "Initializing OLED..."
    )


    oled = SSD1306_I2C(

        OLED_WIDTH,

        OLED_HEIGHT,

        i2c

    )


    display = UnifiedDisplay(
        oled
    )


    print(
        "[OK] OLED initialized\n"
    )


    # ========================================================
    # E70
    # ========================================================

    print(
        "Initializing E70 Transceiver..."
    )


    e70_module = E70Module(

        uart_id=UART_CH,

        tx_pin=UART_TX,

        rx_pin=UART_RX,

        m0_pin=M0_PIN,

        m1_pin=M1_PIN,

        m2_pin=M2_PIN,

        aux_pin=AUX_PIN

    )


    e70_module.configure_fec(

        fec_enabled=True,

        air_rate_kbps=2.5

    )


    print(
        "[OK] E70 Transceiver initialized\n"
    )


    # ========================================================
    # ESP32-CAM AI
    # ========================================================

    print(
        "Initializing ESP32-CAM AI..."
    )


    ai = ESP32AI(

        display=display,

        uart_id=1,

        tx_pin=8,

        rx_pin=9,

        baudrate=115200,

        min_confidence=70.0

    )


    print(
        "[OK] ESP32-CAM AI initialized\n"
    )


    # ========================================================
    # SENSORS
    # ========================================================

    print(
        "Initializing sensors...\n"
    )


    # --------------------------------------------------------
    # BME280
    # --------------------------------------------------------

    sensor_bme, bme_ok = (

        safe_init_sensor(

            "BME280",

            lambda: BME280(

                i2c,

                address=
                    BME280Constants.I2C_ADDR_GND,

                mode=
                    BME280Constants.OVERSAMPLE_X1

            )

        )

    )


    # --------------------------------------------------------
    # ADS1115
    # --------------------------------------------------------

    sensor_adc, ads_ok = (

        safe_init_sensor(

            "ADS1115",

            lambda: ADS1115(

                i2c,

                gain=1

            )

        )

    )


    # --------------------------------------------------------
    # BMI323
    # --------------------------------------------------------

    def init_bmi323():

        mpu = BMI323(
            i2c
        )


        mpu.configure_accelerometer(

            odr=
                ACC_ODR_100HZ,

            range_val=
                ACC_RANGE_2G,

            mode=
                ACC_MODE_NORMAL

        )


        mpu.configure_gyroscope(

            odr=
                ACC_ODR_100HZ,

            range_val=
                GYR_RANGE_2000DPS,

            mode=
                GYR_MODE_NORMAL

        )


        utime.sleep_ms(
            50
        )


        test_accel = (
            mpu.read_acceleration()
        )


        test_gyro = (
            mpu.read_gyroscope()
        )


        if (

            test_accel is None

            or

            test_gyro is None

        ):

            raise Exception(
                "Sensor not responding after configuration"
            )


        return mpu


    sensor_mpu, bmi_ok = (

        safe_init_sensor(

            "BMI323",

            init_bmi323

        )

    )


    # --------------------------------------------------------
    # QMC6309
    # --------------------------------------------------------

    def init_qmc6309():

        qmc = QMC6309(
            i2c
        )


        qmc.initialize_sensor()


        test_read = (
            qmc.read_gauss()
        )


        if test_read is None:

            raise Exception(
                "Sensor not responding after configuration"
            )


        return qmc


    sensor_magnet, qmc_ok = (

        safe_init_sensor(

            "QMC6309",

            init_qmc6309

        )

    )


    # --------------------------------------------------------
    # AGS10
    # --------------------------------------------------------

    sensor_tvoc, ags10_ok = (

        safe_init_sensor(

            "AGS10",

            lambda: AGS10(i2c)

        )

    )


    # --------------------------------------------------------
    # VCNL36821S
    # --------------------------------------------------------

    sensor_prox, vcnl_ok = (

        safe_init_sensor(

            "VCNL36821S",

            lambda: VCNL36821S(i2c)

        )

    )


    print(
        "\n" + "=" * 60
    )

    print(
        "SENSOR INITIALIZATION COMPLETE"
    )

    print(
        "=" * 60 + "\n"
    )


    # ========================================================
    # SENSOR FIELDS
    # ========================================================

    sensor_fields = {}

    all_fields = []


    # --------------------------------------------------------
    # BME280 fields
    # --------------------------------------------------------

    if bme_ok:

        bme_fields = (
            make_bme280_fields(
                sensor_bme
            )
        )


        sensor_fields["bme"] = (
            bme_fields
        )


        all_fields.extend(
            bme_fields
        )

    else:

        sensor_fields["bme"] = None


    # --------------------------------------------------------
    # ADS1115 fields
    # --------------------------------------------------------

    if ads_ok:

        ads_fields = (
            make_ads1115_fields(
                sensor_adc
            )
        )


        sensor_fields["ads"] = (
            ads_fields
        )


        all_fields.extend(
            ads_fields
        )

    else:

        sensor_fields["ads"] = None


    # --------------------------------------------------------
    # BMI323 fields
    # --------------------------------------------------------

    if bmi_ok:

        mpu_fields_accel = (

            make_bmi323_accel_fields(
                sensor_mpu
            )

        )


        mpu_fields_gyro = (

            make_bmi323_gyro_fields(
                sensor_mpu
            )

        )


        sensor_fields[
            "mpu_accel"
        ] = mpu_fields_accel


        sensor_fields[
            "mpu_gyro"
        ] = mpu_fields_gyro


        all_fields.extend(
            mpu_fields_accel
        )


        all_fields.extend(
            mpu_fields_gyro
        )

    else:

        sensor_fields[
            "mpu_accel"
        ] = None


        sensor_fields[
            "mpu_gyro"
        ] = None


    # --------------------------------------------------------
    # AGS10 fields
    # --------------------------------------------------------

    if ags10_ok:

        tvoc_fields = (
            make_ags10_fields(
                sensor_tvoc
            )
        )


        sensor_fields[
            "tvoc"
        ] = tvoc_fields


        all_fields.extend(
            tvoc_fields
        )

    else:

        sensor_fields[
            "tvoc"
        ] = None


    # --------------------------------------------------------
    # QMC6309 fields
    # --------------------------------------------------------

    if qmc_ok:

        magnet_fields = (
            make_qmc6309_fields(
                sensor_magnet
            )
        )


        sensor_fields[
            "magnet"
        ] = magnet_fields


        all_fields.extend(
            magnet_fields
        )

    else:

        sensor_fields[
            "magnet"
        ] = None


    # --------------------------------------------------------
    # VCNL36821S fields
    # --------------------------------------------------------

    if vcnl_ok:

        prox_fields = (
            make_vcnl36821s_fields(
                sensor_prox
            )
        )


        sensor_fields[
            "prox"
        ] = prox_fields


        all_fields.extend(
            prox_fields
        )

    else:

        sensor_fields[
            "prox"
        ] = None


    # ========================================================
    # ENABLED SENSORS
    # ========================================================

    enabled_sensors = {

        "bme":
            bme_ok,

        "ads":
            ads_ok,

        "bmi":
            bmi_ok,

        "ags10":
            ags10_ok,

        "qmc":
            qmc_ok,

        "vcnl":
            vcnl_ok

    }


    # ========================================================
    # BUTTONS
    # ========================================================

    pb1 = DebouncedButton(

        PB1_PIN,

        debounce_ms=20

    )


    pb2 = DebouncedButton(

        PB2_PIN,

        debounce_ms=20

    )


    pb3 = DebouncedButton(

        PB3_PIN,

        debounce_ms=20

    )


    # ========================================================
    # SLIDE SWITCH
    # ========================================================

    slide_switch = SlideSwitch(
        SLIDE_SW_PIN
    )


    # ========================================================
    # STATE MACHINE
    # ========================================================

    state_machine = StateMachine(

        display,

        sensor_fields,

        e70_module,

        enabled_sensors,

        ai_controller=ai,

        buzzer_pin=BUZZER_PIN

    )


    # ========================================================
    # START
    # ========================================================

    print(
        "=============================================="
    )

    print(
        "LilEx demo ready"
    )

    print(
        "ESP32-CAM AI is running in background"
    )

    print(
        "PB3 = Next demo"
    )

    print(
        "PB1 = Previous demo"
    )

    print(
        "PB2 = Next mode / E70 transmit"
    )

    print(
        "=============================================="
    )


    print(
        "\nDemo states:"
    )


    for i in range(
        len(state_machine.states)
    ):

        print(
            "%d: %s"
            %
            (
                i + 1,

                state_machine.states[i][0]
            )
        )


    print()


    # ========================================================
    # MAIN LOOP
    # ========================================================

    while True:

        # ====================================================
        # ESP32-CAM AI
        #
        # IMPORTANT:
        # Check UART FIRST before sensor processing.
        # ====================================================

        ai.update()


        # ====================================================
        # STATE MACHINE UPDATE
        # ====================================================

        state_machine.update()


        # ====================================================
        # SENSOR READINGS
        # ====================================================

        for field in all_fields:

            if field is not None:

                value = (
                    field.get_value()
                )


                if (

                    field.history

                    and

                    field.history.num_channels
                    == 1

                ):

                    field.history.add_sample(
                        [value]
                    )


        # ====================================================
        # PB1
        # Previous state
        # ====================================================

        if pb1.is_pressed():

            state_machine.prev_state()


        # ====================================================
        # PB2
        # ====================================================

        if pb2.is_pressed():

            if len(
                state_machine.states
            ) > 0:

                current_state_name = (

                    state_machine.states[
                        state_machine.current_state
                    ][0]

                )


                # ------------------------------------------------
                # E70
                # ------------------------------------------------

                if current_state_name == (
                    "E70 Transceiver"
                ):

                    slide_switch_state = (
                        slide_switch.get_state()
                    )


                    if slide_switch_state == 0:

                        test_message = (

                            "TEST_%d"

                            %

                            state_machine.e70_tx_count

                        )


                        state_machine.e70_transmit(
                            test_message
                        )


                # ------------------------------------------------
                # Other states
                # ------------------------------------------------

                else:

                    state_machine.next_mode()


        # ====================================================
        # PB3
        # Next state
        # ====================================================

        if pb3.is_pressed():

            state_machine.next_state()


        # ====================================================
        # E70 STATE
        # ====================================================

        if len(
            state_machine.states
        ) > 0:

            current_state_name = (

                state_machine.states[
                    state_machine.current_state
                ][0]

            )


            if current_state_name == (
                "E70 Transceiver"
            ):

                slide_switch_state = (
                    slide_switch.get_state()
                )


                state_machine.current_mode = (
                    slide_switch_state
                )


                # ------------------------------------------------
                # E70 receive
                # ------------------------------------------------

                if slide_switch_state == 1:

                    state_machine.e70_receive_check()


        # ====================================================
        # OLED
        # ====================================================

        if len(
            state_machine.states
        ) > 0:

            current_state_name = (

                state_machine.states[
                    state_machine.current_state
                ][0]

            )


            if current_state_name == (
                "E70 Transceiver"
            ):

                state_machine.render(
                    slide_switch.get_state()
                )


            else:

                state_machine.render()


        # ====================================================
        # SMALL DELAY
        # ====================================================

        utime.sleep_ms(
            10
        )


# ============================================================
# START PROGRAM
# ============================================================

if __name__ == "__main__":

    main()