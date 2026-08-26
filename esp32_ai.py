from machine import Pin, UART


# ============================================================
# ESP32-CAM AI LIBRARY
# ============================================================
#
# UART:
#
# Pico GP8 = TX
# Pico GP9 = RX
#
# ESP32-CAM TX -> Pico GP9
#
#
# Expected packets:
#
# AI,0,black,93.2
# AI,1,white,87.5
# AI,2,red,91.4
#
#
# Class mapping:
#
# Class 0 -> LED1
# Class 1 -> LED2
# Class 2 -> LED3
# ============================================================


class ESP32AI:

    def __init__(
        self,
        display=None,
        uart_id=1,
        tx_pin=8,
        rx_pin=9,
        baudrate=115200,
        min_confidence=70.0
    ):

        # ----------------------------------------------------
        # OLED display
        # ----------------------------------------------------

        self.display = display


        # ----------------------------------------------------
        # Confidence threshold
        # ----------------------------------------------------

        self.min_confidence = (
            min_confidence
        )


        # ----------------------------------------------------
        # UART
        # ----------------------------------------------------

        self.uart = UART(

            uart_id,

            baudrate=baudrate,

            tx=Pin(tx_pin),

            rx=Pin(rx_pin)

        )


        # ----------------------------------------------------
        # LEDs
        # ----------------------------------------------------

        from config import (
            LED1_PIN,
            LED2_PIN,
            LED3_PIN
        )


        self.led1 = Pin(
            LED1_PIN,
            Pin.OUT
        )


        self.led2 = Pin(
            LED2_PIN,
            Pin.OUT
        )


        self.led3 = Pin(
            LED3_PIN,
            Pin.OUT
        )


        # ----------------------------------------------------
        # AI result
        # ----------------------------------------------------

        self.class_index = None

        self.label = ""

        self.confidence = 0.0


        # ----------------------------------------------------
        # Statistics
        # ----------------------------------------------------

        self.packet_count = 0


        # ----------------------------------------------------
        # LEDs OFF
        # ----------------------------------------------------

        self.all_leds_off()


        print()

        print(
            "================================"
        )

        print(
            "ESP32-CAM AI Receiver"
        )

        print(
            "================================"
        )

        print(
            "UART%d"
            % uart_id
        )

        print(
            "TX = GP%d"
            % tx_pin
        )

        print(
            "RX = GP%d"
            % rx_pin
        )

        print(
            "Baudrate = %d"
            % baudrate
        )

        print(
            "Class 0 -> LED1 GP%d"
            % LED1_PIN
        )

        print(
            "Class 1 -> LED2 GP%d"
            % LED2_PIN
        )

        print(
            "Class 2 -> LED3 GP%d"
            % LED3_PIN
        )

        print(
            "Minimum confidence:",
            min_confidence,
            "%"
        )

        print(
            "Waiting for ESP32-CAM AI..."
        )

        print()


    # ========================================================
    # ALL LEDS OFF
    # ========================================================

    def all_leds_off(self):

        self.led1.off()

        self.led2.off()

        self.led3.off()


    # ========================================================
    # CLASS -> LED
    # ========================================================

    def set_led_from_class(
        self,
        class_index
    ):

        self.all_leds_off()


        if class_index == 0:

            self.led1.on()

            print(
                "Class 0 -> LED1 ON"
            )


        elif class_index == 1:

            self.led2.on()

            print(
                "Class 1 -> LED2 ON"
            )


        elif class_index == 2:

            self.led3.on()

            print(
                "Class 2 -> LED3 ON"
            )


        else:

            print(
                "Class",
                class_index,
                "has no LED mapping"
            )


    # ========================================================
    # PROCESS AI MESSAGE
    # ========================================================

    def process_message(
        self,
        message
    ):

        message = message.strip()


        # ----------------------------------------------------
        # Ignore anything that isn't an AI packet
        # ----------------------------------------------------

        if not message.startswith(
            "AI,"
        ):

            print(
                "Ignoring:",
                message
            )

            return False


        try:

            # ------------------------------------------------
            # Remove AI,
            # ------------------------------------------------

            data = message[3:]


            # ------------------------------------------------
            # Split packet
            # ------------------------------------------------

            parts = data.split(",")


            if len(parts) != 3:

                print(
                    "Invalid AI packet:",
                    message
                )

                return False


            # ------------------------------------------------
            # Extract class
            # ------------------------------------------------

            class_index = int(
                parts[0]
            )


            # ------------------------------------------------
            # Extract label
            # ------------------------------------------------

            label = parts[1]


            # ------------------------------------------------
            # Extract confidence
            # ------------------------------------------------

            confidence = float(
                parts[2]
            )


            # ------------------------------------------------
            # Save latest result
            # ------------------------------------------------

            self.class_index = (
                class_index
            )

            self.label = (
                label
            )

            self.confidence = (
                confidence
            )


            self.packet_count += 1


            # ------------------------------------------------
            # Print result
            # ------------------------------------------------

            print()

            print(
                "=============================="
            )

            print(
                "AI RESULT"
            )

            print(
                "Class:",
                class_index
            )

            print(
                "Label:",
                label
            )

            print(
                "Confidence:",
                confidence,
                "%"
            )


            # ------------------------------------------------
            # Confidence check
            # ------------------------------------------------

            if confidence < self.min_confidence:

                print(
                    "Confidence below",
                    self.min_confidence,
                    "%"
                )

                print(
                    "All LEDs OFF"
                )

                self.all_leds_off()

                print(
                    "=============================="
                )

                return True


            # ------------------------------------------------
            # Class -> LED
            # ------------------------------------------------

            self.set_led_from_class(
                class_index
            )


            print(
                "=============================="
            )


            return True


        except Exception as e:

            print(
                "Error processing AI packet:",
                e
            )

            return False


    # ========================================================
    # UPDATE
    # ========================================================
    #
    # This follows the same UART logic as your working
    # standalone program.
    # ========================================================

    def update(self):

        if self.uart.any():

            data = self.uart.readline()


            if data:

                try:

                    message = data.decode(
                        "utf-8"
                    ).strip()


                    print(
                        "Received:",
                        message
                    )


                    self.process_message(
                        message
                    )


                    return True


                except Exception as e:

                    print(
                        "UART decode error:",
                        e
                    )


        return False


    # ========================================================
    # OLED
    # ========================================================

    def render_oled(self):

        if self.display is None:

            return


        oled = self.display.oled


        oled.fill(0)


        # ----------------------------------------------------
        # Header
        # ----------------------------------------------------

        oled.text(
            "ESP32 AI",
            0,
            0
        )


        # ----------------------------------------------------
        # No result
        # ----------------------------------------------------

        if not self.has_result():

            oled.text(
                "Waiting...",
                0,
                20
            )

            oled.text(
                "ESP32-CAM",
                0,
                40
            )

            oled.show()

            return


        # ----------------------------------------------------
        # Class
        # ----------------------------------------------------

        oled.text(

            "Class: %d"
            %
            self.class_index,

            0,
            16

        )


        # ----------------------------------------------------
        # Label
        # ----------------------------------------------------

        oled.text(

            str(
                self.label
            )[:16],

            0,
            32

        )


        # ----------------------------------------------------
        # Confidence
        # ----------------------------------------------------

        oled.text(

            "Conf: %.1f%%"
            %
            self.confidence,

            0,
            48

        )


        # ----------------------------------------------------
        # LED
        # ----------------------------------------------------

        if self.confidence < self.min_confidence:

            oled.text(
                "Low confidence",
                0,
                56
            )


        elif self.class_index == 0:

            oled.text(
                "LED1 ON",
                0,
                56
            )


        elif self.class_index == 1:

            oled.text(
                "LED2 ON",
                0,
                56
            )


        elif self.class_index == 2:

            oled.text(
                "LED3 ON",
                0,
                56
            )


        else:

            oled.text(
                "No LED",
                0,
                56
            )


        oled.show()


    # ========================================================
    # HAS RESULT
    # ========================================================

    def has_result(self):

        return (
            self.class_index is not None
        )


    # ========================================================
    # GET CLASS
    # ========================================================

    def get_class(self):

        return self.class_index


    # ========================================================
    # GET LABEL
    # ========================================================

    def get_label(self):

        return self.label


    # ========================================================
    # GET CONFIDENCE
    # ========================================================

    def get_confidence(self):

        return self.confidence


    # ========================================================
    # GET RESULT
    # ========================================================

    def get_result(self):

        return (

            self.class_index,

            self.label,

            self.confidence

        )


    # ========================================================
    # CLEAR
    # ========================================================

    def clear(self):

        self.class_index = None

        self.label = ""

        self.confidence = 0.0

        self.all_leds_off()