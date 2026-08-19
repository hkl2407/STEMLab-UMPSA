#include <Your zip file>
#include "edge-impulse-sdk/dsp/image/image.hpp"

#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>

#include <Adafruit_MQTT.h>
#include <Adafruit_MQTT_Client.h>


// =====================================================
// AI THINKER ESP32-CAM
// =====================================================

#define CAMERA_MODEL_AI_THINKER

#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5

#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22


// =====================================================
// EDGE IMPULSE CAMERA SETTINGS
// =====================================================

#define EI_CAMERA_RAW_FRAME_BUFFER_COLS 320
#define EI_CAMERA_RAW_FRAME_BUFFER_ROWS 240
#define EI_CAMERA_FRAME_BYTE_SIZE       3


// =====================================================
// WIFI
// =====================================================
//
// Use a 2.4 GHz Wi-Fi network.
// ESP32-CAM does not connect to 5 GHz Wi-Fi.
//
// =====================================================

const char* WIFI_SSID =
    "YOUR_WIFI_NAME";

const char* WIFI_PASSWORD =
    "YOUR_WIFI_PASSWORD";

#define WIFI_CONNECT_TIMEOUT_MS   20000UL
#define WIFI_RETRY_INTERVAL_MS    10000UL

unsigned long lastWifiAttemptMs = 0;


// =====================================================
// WEB SERVER
// =====================================================

WebServer server(80);


// =====================================================
// ADAFRUIT IO
// =====================================================

#define AIO_SERVER        "io.adafruit.com"
#define AIO_SERVERPORT    1883

#define AIO_USERNAME      "YOUR_ADAFRUIT_USERNAME"
#define AIO_KEY           "YOUR_ADAFRUIT_IO_KEY"

#define AIO_FEED_LABEL       "ai-label"
#define AIO_FEED_CONFIDENCE  "ai-confidence"


WiFiClient mqttNetClient;


Adafruit_MQTT_Client mqtt(
    &mqttNetClient,
    AIO_SERVER,
    AIO_SERVERPORT,
    AIO_USERNAME,
    AIO_KEY
);


Adafruit_MQTT_Publish feedLabel =
    Adafruit_MQTT_Publish(
        &mqtt,
        AIO_USERNAME "/feeds/" AIO_FEED_LABEL
    );


Adafruit_MQTT_Publish feedConfidence =
    Adafruit_MQTT_Publish(
        &mqtt,
        AIO_USERNAME "/feeds/" AIO_FEED_CONFIDENCE
    );


// =====================================================
// ADAFRUIT IO SETTINGS
// =====================================================

#define CONFIDENCE_THRESHOLD        0.70f

#define STABLE_READINGS_REQUIRED    3

#define MIN_PUBLISH_INTERVAL_MS     5000UL

#define HEARTBEAT_INTERVAL_MS       60000UL

#define MQTT_RETRY_INTERVAL_MS      5000UL

#define MQTT_PING_INTERVAL_MS       120000UL


String candidateLabel = "";

uint8_t stableCount = 0;

String lastPublishedLabel = "";

unsigned long lastPublishMs = 0;

unsigned long lastMqttAttemptMs = 0;

unsigned long lastMqttTrafficMs = 0;


// =====================================================
// CAMERA MUTEX
// =====================================================

SemaphoreHandle_t cameraMutex;


// =====================================================
// AI RESULT
// =====================================================

String latestLabel =
    "Starting...";

float latestConfidence =
    0.0;


// =====================================================
// EDGE IMPULSE VARIABLES
// =====================================================

static bool debug_nn = false;

static bool is_initialised = false;

uint8_t *snapshot_buf;


// =====================================================
// CAMERA CONFIGURATION
// =====================================================

static camera_config_t camera_config = {

    .pin_pwdn = PWDN_GPIO_NUM,

    .pin_reset = RESET_GPIO_NUM,

    .pin_xclk = XCLK_GPIO_NUM,

    .pin_sccb_sda = SIOD_GPIO_NUM,

    .pin_sccb_scl = SIOC_GPIO_NUM,


    .pin_d7 = Y9_GPIO_NUM,

    .pin_d6 = Y8_GPIO_NUM,

    .pin_d5 = Y7_GPIO_NUM,

    .pin_d4 = Y6_GPIO_NUM,

    .pin_d3 = Y5_GPIO_NUM,

    .pin_d2 = Y4_GPIO_NUM,

    .pin_d1 = Y3_GPIO_NUM,

    .pin_d0 = Y2_GPIO_NUM,


    .pin_vsync = VSYNC_GPIO_NUM,

    .pin_href = HREF_GPIO_NUM,

    .pin_pclk = PCLK_GPIO_NUM,


    .xclk_freq_hz = 20000000,

    .ledc_timer = LEDC_TIMER_0,

    .ledc_channel = LEDC_CHANNEL_0,


    .pixel_format = PIXFORMAT_JPEG,

    .frame_size = FRAMESIZE_QVGA,

    .jpeg_quality = 12,


    // Two buffers allow the camera to operate
    // more smoothly.

    .fb_count = 2,

    .fb_location = CAMERA_FB_IN_PSRAM,

    .grab_mode = CAMERA_GRAB_LATEST
};


// =====================================================
// FUNCTION DECLARATIONS
// =====================================================

bool ei_camera_init(void);

void ei_camera_deinit(void);

bool ei_camera_capture(
    uint32_t img_width,
    uint32_t img_height,
    uint8_t *out_buf
);

static int ei_camera_get_data(
    size_t offset,
    size_t length,
    float *out_ptr
);


void handleRoot();

void handleFrame();

void handleResult();


void wifiEnsureConnected();

bool mqttEnsureConnected();

void mqttKeepAlive();

void maybePublishResult(
    const String &label,
    float confidenceFraction
);


// =====================================================
// WEB PAGE
// =====================================================

const char webpage[] PROGMEM = R"rawliteral(

<!DOCTYPE html>

<html>

<head>

<meta name="viewport"
      content="width=device-width, initial-scale=1">

<title>ESP32-CAM AI Vision</title>


<style>

body {

    font-family:
        Arial,
        sans-serif;

    text-align:
        center;

    margin:
        20px;

    background:
        #f2f2f2;

}


h1 {

    font-size:
        26px;

}


#camera {

    width:
        100%;

    max-width:
        640px;

    border:
        3px solid #333;

    background:
        black;

}


#result {

    max-width:
        640px;

    margin:
        20px auto;

    padding:
        20px;

    background:
        white;

    border-radius:
        10px;

}


#label {

    font-size:
        34px;

    font-weight:
        bold;

}


#confidence {

    font-size:
        22px;

    margin-top:
        10px;

}


#status {

    margin-top:
        10px;

    font-size:
        16px;

}


#cloud {

    margin-top:
        10px;

    font-size:
        15px;

    color:
        #555;

}

</style>

</head>


<body>


<h1>
ESP32-CAM AI Vision
</h1>


<img id="camera"
     src="/frame"
     alt="Camera">


<div id="result">


    <div>
        Detected:
    </div>


    <div id="label">

        Starting...

    </div>


    <div id="confidence">

        Confidence: --

    </div>


    <div id="status">

        AI starting...

    </div>


    <div id="cloud">

        Adafruit IO: --

    </div>


</div>


<script>


// =====================================================
// CAMERA
// =====================================================

let running = true;

let cameraTimer = null;


const camera =
    document.getElementById(
        "camera"
    );


// =====================================================
// GET ONE CAMERA FRAME
// =====================================================

async function updateFrame()
{

    if (!running)
        return;


    try
    {

        const response =
            await fetch(
                "/frame?t=" +
                Date.now()
            );


        if (!response.ok)
        {

            throw new Error(
                "Camera request failed"
            );

        }


        const blob =
            await response.blob();


        const imageURL =
            URL.createObjectURL(
                blob
            );


        camera.onload =
            function()
            {

                URL.revokeObjectURL(
                    imageURL
                );

            };


        camera.src =
            imageURL;

    }

    catch(error)
    {

        console.log(
            "Camera:",
            error
        );

    }

}


// =====================================================
// AI RESULT
// =====================================================

async function updateResult()
{

    try
    {

        const response =
            await fetch(
                "/result?t=" +
                Date.now()
            );


        if (!response.ok)
            return;


        const data =
            await response.json();


        document.getElementById(
            "label"
        ).innerHTML =
            data.label;


        document.getElementById(
            "confidence"
        ).innerHTML =
            "Confidence: " +
            data.confidence +
            "%";


        document.getElementById(
            "status"
        ).innerHTML =
            "AI running";


        document.getElementById(
            "cloud"
        ).innerHTML =

            "Adafruit IO: " +
            data.cloud +
            " | last sent: " +
            data.published;

    }

    catch(error)
    {

        console.log(
            "Result:",
            error
        );

    }

}


// =====================================================
// START CAMERA
// =====================================================

function startCamera()
{

    running = true;


    updateFrame();


    /*
       200 ms = maximum 5 requests/second.

       The ESP32-CAM + AI inference will determine
       the actual update rate.

       We are deliberately NOT using 15 FPS yet.
    */

    cameraTimer =
        setInterval(
            updateFrame,
            200
        );

}


// =====================================================
// START
// =====================================================

startCamera();


setInterval(
    updateResult,
    1000
);


updateResult();


</script>


</body>

</html>

)rawliteral";


// =====================================================
// SETUP
// =====================================================

void setup()
{

    Serial.begin(
        115200
    );


    delay(1000);


    Serial.println();

    Serial.println(
        "================================"
    );

    Serial.println(
        " ESP32-CAM AI VISION"
    );

    Serial.println(
        "================================"
    );


    // =================================================
    // Allocate Edge Impulse buffer
    // =================================================

    snapshot_buf =
        (uint8_t*)malloc(

            EI_CAMERA_RAW_FRAME_BUFFER_COLS *
            EI_CAMERA_RAW_FRAME_BUFFER_ROWS *
            EI_CAMERA_FRAME_BYTE_SIZE

        );


    if (
        snapshot_buf == nullptr
    )
    {

        Serial.println(
            "ERROR: AI buffer allocation failed."
        );

        while (true)
        {
            delay(1000);
        }

    }


    Serial.println(
        "AI buffer allocated."
    );


    // =================================================
    // Camera mutex
    // =================================================

    cameraMutex =
        xSemaphoreCreateMutex();


    if (
        cameraMutex == NULL
    )
    {

        Serial.println(
            "ERROR: Camera mutex failed."
        );

        while (true)
        {
            delay(1000);
        }

    }


    // =================================================
    // Initialize camera
    // =================================================

    if (
        ei_camera_init() == false
    )
    {

        Serial.println(
            "Camera initialization failed."
        );

        while (true)
        {
            delay(1000);
        }

    }


    Serial.println(
        "Camera initialized."
    );


    // =================================================
    // Wi-Fi station mode
    // =================================================

    WiFi.mode(
        WIFI_STA
    );


    WiFi.setSleep(
        false
    );


    WiFi.setAutoReconnect(
        true
    );


    Serial.print(
        "Connecting to Wi-Fi: "
    );

    Serial.println(
        WIFI_SSID
    );


    WiFi.begin(
        WIFI_SSID,
        WIFI_PASSWORD
    );


    unsigned long wifiStart =
        millis();


    while (

        WiFi.status() != WL_CONNECTED
        &&
        (millis() - wifiStart)
        < WIFI_CONNECT_TIMEOUT_MS

    )
    {

        delay(400);

        Serial.print(
            "."
        );

    }


    Serial.println();


    if (
        WiFi.status() ==
        WL_CONNECTED
    )
    {

        Serial.println(
            "Wi-Fi connected."
        );


        Serial.print(
            "IP address: "
        );

        Serial.println(
            WiFi.localIP()
        );


        Serial.print(
            "Open in browser: http://"
        );

        Serial.println(
            WiFi.localIP()
        );

    }

    else
    {

        Serial.println(
            "Wi-Fi connection failed."
        );

        Serial.println(
            "Will retry automatically."
        );

    }


    // =================================================
    // Web server
    // =================================================

    server.on(
        "/",
        HTTP_GET,
        handleRoot
    );


    server.on(
        "/frame",
        HTTP_GET,
        handleFrame
    );


    server.on(
        "/result",
        HTTP_GET,
        handleResult
    );


    server.begin();


    Serial.println(
        "Web server started."
    );


    // =================================================
    // Adafruit IO
    // =================================================

    Serial.println(
        "Connecting to Adafruit IO..."
    );


    mqttEnsureConnected();


    // =================================================
    // Start AI
    // =================================================

    Serial.println(
        "Starting Edge Impulse inference..."
    );


    delay(2000);

}


// =====================================================
// MAIN LOOP
// =====================================================

void loop()
{

    // -------------------------------------------------
    // Web server
    // -------------------------------------------------

    server.handleClient();


    // -------------------------------------------------
    // Wi-Fi maintenance
    // -------------------------------------------------

    wifiEnsureConnected();


    // -------------------------------------------------
    // MQTT maintenance
    // -------------------------------------------------

    mqttKeepAlive();


    // -------------------------------------------------
    // Give web server time
    // -------------------------------------------------

    delay(2);


    // -------------------------------------------------
    // Edge Impulse
    // -------------------------------------------------

    if (
        ei_sleep(5) !=
        EI_IMPULSE_OK
    )
    {
        return;
    }


    // -------------------------------------------------
    // Create signal
    // -------------------------------------------------

    ei::signal_t signal;


    signal.total_length =
        EI_CLASSIFIER_INPUT_WIDTH *
        EI_CLASSIFIER_INPUT_HEIGHT;


    signal.get_data =
        &ei_camera_get_data;


    // -------------------------------------------------
    // Capture image for AI
    // -------------------------------------------------

    if (
        ei_camera_capture(

            (size_t)
            EI_CLASSIFIER_INPUT_WIDTH,

            (size_t)
            EI_CLASSIFIER_INPUT_HEIGHT,

            snapshot_buf

        ) == false
    )
    {

        Serial.println(
            "AI camera capture failed."
        );

        return;

    }


    // -------------------------------------------------
    // Run classifier
    // -------------------------------------------------

    ei_impulse_result_t result =
        { 0 };


    EI_IMPULSE_ERROR err =
        run_classifier(

            &signal,

            &result,

            debug_nn

        );


    if (
        err != EI_IMPULSE_OK
    )
    {

        Serial.printf(
            "Classifier error: %d\n",
            err
        );

        return;

    }


    // =================================================
    // CLASSIFICATION MODEL
    // =================================================

#if EI_CLASSIFIER_OBJECT_DETECTION == 0

    float highest =
        0.0;


    String bestLabel =
        "unknown";


    Serial.println();

    Serial.println(
        "Predictions:"
    );


    for (

        uint16_t i = 0;

        i < EI_CLASSIFIER_LABEL_COUNT;

        i++

    )
    {

        float value =
            result.classification[i].value;


        Serial.print(
            "  "
        );


        Serial.print(
            ei_classifier_inferencing_categories[i]
        );


        Serial.print(
            ": "
        );


        Serial.println(
            value,
            5
        );


        if (
            value > highest
        )
        {

            highest =
                value;


            bestLabel =
                ei_classifier_inferencing_categories[i];

        }

    }


    // -------------------------------------------------
    // Store result
    // -------------------------------------------------

    latestLabel =
        bestLabel;


    latestConfidence =
        highest * 100.0;


    Serial.print(
        "Detected: "
    );

    Serial.println(
        latestLabel
    );


    Serial.print(
        "Confidence: "
    );

    Serial.print(
        latestConfidence,
        1
    );

    Serial.println(
        "%"
    );


    // -------------------------------------------------
    // Adafruit IO
    // -------------------------------------------------

    maybePublishResult(
        bestLabel,
        highest
    );


// =====================================================
// OBJECT DETECTION MODEL
// =====================================================

#else

    float highest =
        0.0;


    String bestLabel =
        "none";


    Serial.println();

    Serial.println(
        "Objects:"
    );


    for (

        size_t i = 0;

        i < result.bounding_boxes_count;

        i++

    )
    {

        ei_impulse_result_bounding_box_t bb =
            result.bounding_boxes[i];


        if (
            bb.value == 0
        )
        {
            continue;
        }


        Serial.printf(

            "  %s (%.5f) "
            "[x:%u y:%u w:%u h:%u]\n",

            bb.label,

            bb.value,

            bb.x,

            bb.y,

            bb.width,

            bb.height

        );


        if (
            bb.value > highest
        )
        {

            highest =
                bb.value;


            bestLabel =
                String(
                    bb.label
                );

        }

    }


    latestLabel =
        bestLabel;


    latestConfidence =
        highest * 100.0;


    Serial.print(
        "Detected: "
    );

    Serial.println(
        latestLabel
    );


    Serial.print(
        "Confidence: "
    );

    Serial.print(
        latestConfidence,
        1
    );

    Serial.println(
        "%"
    );


    maybePublishResult(
        bestLabel,
        highest
    );

#endif

}


// =====================================================
// ROOT PAGE
// =====================================================

void handleRoot()
{

    server.send(
        200,
        "text/html",
        webpage
    );

}


// =====================================================
// CAMERA FRAME
// =====================================================
//
// This is the important replacement for the old
// port-81 MJPEG stream.
//
// Browser requests:
//
//     /frame
//
// ESP32 returns one complete JPEG.
//
// =====================================================

void handleFrame()
{

    // -------------------------------------------------
    // Lock camera
    // -------------------------------------------------

    if (
        xSemaphoreTake(
            cameraMutex,
            pdMS_TO_TICKS(1000)
        ) != pdTRUE
    )
    {

        server.send(
            503,
            "text/plain",
            "Camera busy"
        );

        return;

    }


    // -------------------------------------------------
    // Capture JPEG
    // -------------------------------------------------

    camera_fb_t *fb =
        esp_camera_fb_get();


    if (!fb)
    {

        xSemaphoreGive(
            cameraMutex
        );


        server.send(
            500,
            "text/plain",
            "Camera capture failed"
        );


        return;

    }


    // -------------------------------------------------
    // Send JPEG to browser
    // -------------------------------------------------

    server.sendHeader(
        "Cache-Control",
        "no-cache, no-store, must-revalidate"
    );


    server.sendHeader(
        "Pragma",
        "no-cache"
    );


    server.sendHeader(
        "Expires",
        "0"
    );


    server.sendHeader(
        "Access-Control-Allow-Origin",
        "*"
    );


    server.send_P(

        200,

        "image/jpeg",

        (const char*)fb->buf,

        fb->len

    );


    // -------------------------------------------------
    // Release frame
    // -------------------------------------------------

    esp_camera_fb_return(
        fb
    );


    xSemaphoreGive(
        cameraMutex
    );

}


// =====================================================
// AI RESULT
// =====================================================

void handleResult()
{

    String json =
        "{";


    json +=
        "\"label\":\"";


    json +=
        latestLabel;


    json +=
        "\",";


    json +=
        "\"confidence\":\"";


    json +=
        String(
            latestConfidence,
            1
        );


    json +=
        "\",";


    // -------------------------------------------------
    // Adafruit IO connection status
    // -------------------------------------------------

    json +=
        "\"cloud\":\"";


    if (
        WiFi.status() !=
        WL_CONNECTED
    )
    {

        json +=
            "no wifi";

    }

    else if (
        mqtt.connected()
    )
    {

        json +=
            "connected";

    }

    else
    {

        json +=
            "offline";

    }


    json +=
        "\",";


    // -------------------------------------------------
    // Last published result
    // -------------------------------------------------

    json +=
        "\"published\":\"";


    if (
        lastPublishedLabel.length() == 0
    )
    {

        json +=
            "nothing yet";

    }

    else
    {

        json +=
            lastPublishedLabel;


        json +=
            " (";


        json +=
            String(
                (millis() - lastPublishMs)
                / 1000UL
            );


        json +=
            "s ago)";

    }


    json +=
        "\"";


    json +=
        "}";


    server.send(
        200,
        "application/json",
        json
    );

}


// =====================================================
// EDGE IMPULSE CAMERA INITIALIZATION
// =====================================================

bool ei_camera_init(void)
{

    if (
        is_initialised
    )
    {
        return true;
    }


    esp_err_t err =
        esp_camera_init(
            &camera_config
        );


    if (
        err != ESP_OK
    )
    {

        Serial.printf(

            "Camera init failed "
            "with error 0x%x\n",

            err

        );


        return false;

    }


    sensor_t *s =
        esp_camera_sensor_get();


    if (
        s->id.PID ==
        OV3660_PID
    )
    {

        s->set_vflip(
            s,
            1
        );


        s->set_brightness(
            s,
            1
        );


        s->set_saturation(
            s,
            0
        );

    }


    is_initialised =
        true;


    return true;

}


// =====================================================
// CAMERA DEINITIALIZATION
// =====================================================

void ei_camera_deinit(void)
{

    esp_err_t err =
        esp_camera_deinit();


    if (
        err != ESP_OK
    )
    {

        ei_printf(
            "Camera deinit failed\n"
        );


        return;

    }


    is_initialised =
        false;

}


// =====================================================
// EDGE IMPULSE CAMERA CAPTURE
// =====================================================

bool ei_camera_capture(

    uint32_t img_width,

    uint32_t img_height,

    uint8_t *out_buf

)
{

    bool do_resize =
        false;


    if (
        !is_initialised
    )
    {

        ei_printf(
            "ERR: Camera is not initialized\r\n"
        );


        return false;

    }


    // -------------------------------------------------
    // Lock camera
    // -------------------------------------------------

    if (
        xSemaphoreTake(
            cameraMutex,
            pdMS_TO_TICKS(1000)
        ) != pdTRUE
    )
    {

        Serial.println(
            "AI could not lock camera."
        );


        return false;

    }


    // -------------------------------------------------
    // Capture
    // -------------------------------------------------

    camera_fb_t *fb =
        esp_camera_fb_get();


    if (!fb)
    {

        xSemaphoreGive(
            cameraMutex
        );


        ei_printf(
            "Camera capture failed\n"
        );


        return false;

    }


    // -------------------------------------------------
    // JPEG → RGB888
    // -------------------------------------------------

    bool converted =
        fmt2rgb888(

            fb->buf,

            fb->len,

            PIXFORMAT_JPEG,

            snapshot_buf

        );


    esp_camera_fb_return(
        fb
    );


    xSemaphoreGive(
        cameraMutex
    );


    if (!converted)
    {

        ei_printf(
            "Conversion failed\n"
        );


        return false;

    }


    // -------------------------------------------------
    // Resize for Edge Impulse
    // -------------------------------------------------

    if (

        (img_width !=
         EI_CAMERA_RAW_FRAME_BUFFER_COLS)

        ||

        (img_height !=
         EI_CAMERA_RAW_FRAME_BUFFER_ROWS)

    )
    {

        do_resize =
            true;

    }


    if (do_resize)
    {

        ei::image::processing::
            crop_and_interpolate_rgb888(

                out_buf,

                EI_CAMERA_RAW_FRAME_BUFFER_COLS,

                EI_CAMERA_RAW_FRAME_BUFFER_ROWS,

                out_buf,

                img_width,

                img_height

            );

    }


    return true;

}


// =====================================================
// EDGE IMPULSE DATA CALLBACK
// =====================================================

static int ei_camera_get_data(

    size_t offset,

    size_t length,

    float *out_ptr

)
{

    size_t pixel_ix =
        offset * 3;


    size_t pixels_left =
        length;


    size_t out_ptr_ix =
        0;


    while (
        pixels_left != 0
    )
    {

        // BGR → RGB

        out_ptr[out_ptr_ix] =

            (snapshot_buf[pixel_ix + 2]
             << 16)

            +

            (snapshot_buf[pixel_ix + 1]
             << 8)

            +

            snapshot_buf[pixel_ix];


        out_ptr_ix++;

        pixel_ix += 3;

        pixels_left--;

    }


    return 0;

}


// =====================================================
// WIFI WATCHDOG
// =====================================================

void wifiEnsureConnected()
{

    if (
        WiFi.status() ==
        WL_CONNECTED
    )
    {

        return;

    }


    unsigned long now =
        millis();


    if (
        (now - lastWifiAttemptMs)
        <
        WIFI_RETRY_INTERVAL_MS
    )
    {

        return;

    }


    lastWifiAttemptMs =
        now;


    Serial.println(
        "Wi-Fi disconnected."
    );


    Serial.println(
        "Reconnecting..."
    );


    WiFi.disconnect();


    WiFi.begin(
        WIFI_SSID,
        WIFI_PASSWORD
    );

}


// =====================================================
// MQTT CONNECTION
// =====================================================

bool mqttEnsureConnected()
{

    if (
        WiFi.status() !=
        WL_CONNECTED
    )
    {

        return false;

    }


    if (
        mqtt.connected()
    )
    {

        return true;

    }


    unsigned long now =
        millis();


    if (

        lastMqttAttemptMs != 0

        &&

        (now - lastMqttAttemptMs)
        <
        MQTT_RETRY_INTERVAL_MS

    )
    {

        return false;

    }


    lastMqttAttemptMs =
        now;


    int8_t ret =
        mqtt.connect();


    if (
        ret == 0
    )
    {

        Serial.println(
            "Adafruit IO connected."
        );


        lastMqttTrafficMs =
            millis();


        return true;

    }


    Serial.print(
        "Adafruit IO connect failed: "
    );


    Serial.println(
        mqtt.connectErrorString(
            ret
        )
    );


    mqtt.disconnect();


    return false;

}


// =====================================================
// MQTT KEEP ALIVE
// =====================================================

void mqttKeepAlive()
{

    if (
        !mqtt.connected()
    )
    {

        return;

    }


    unsigned long now =
        millis();


    if (

        (now - lastMqttTrafficMs)
        <
        MQTT_PING_INTERVAL_MS

    )
    {

        return;

    }


    lastMqttTrafficMs =
        now;


    if (
        !mqtt.ping()
    )
    {

        Serial.println(
            "Adafruit IO ping failed."
        );


        mqtt.disconnect();

    }

}


// =====================================================
// ADAFRUIT IO PUBLISHING
// =====================================================

void maybePublishResult(

    const String &label,

    float confidenceFraction

)
{

    unsigned long now =
        millis();


    // -------------------------------------------------
    // Gate 1: confidence
    // -------------------------------------------------

    if (
        confidenceFraction
        <
        CONFIDENCE_THRESHOLD
    )
    {

        stableCount =
            0;


        candidateLabel =
            "";


        return;

    }


    // -------------------------------------------------
    // Gate 2: stability
    // -------------------------------------------------

    if (
        label ==
        candidateLabel
    )
    {

        if (
            stableCount < 255
        )
        {

            stableCount++;

        }

    }

    else
    {

        candidateLabel =
            label;


        stableCount =
            1;

    }


    if (
        stableCount
        <
        STABLE_READINGS_REQUIRED
    )
    {

        return;

    }


    // -------------------------------------------------
    // Gate 3: label changed or heartbeat
    // -------------------------------------------------

    bool labelChanged =
        (
            label !=
            lastPublishedLabel
        );


    bool heartbeatDue =

        (
            lastPublishMs != 0
        )

        &&

        (
            (now - lastPublishMs)
            >=
            HEARTBEAT_INTERVAL_MS
        );


    if (
        !labelChanged
        &&
        !heartbeatDue
    )
    {

        return;

    }


    // -------------------------------------------------
    // Gate 4: rate limit
    // -------------------------------------------------

    if (

        lastPublishMs != 0

        &&

        (now - lastPublishMs)
        <
        MIN_PUBLISH_INTERVAL_MS

    )
    {

        return;

    }


    // -------------------------------------------------
    // Connect MQTT
    // -------------------------------------------------

    if (
        !mqttEnsureConnected()
    )
    {

        return;

    }


    // -------------------------------------------------
    // Prepare data
    // -------------------------------------------------

    char labelBuf[64];

    char confBuf[16];


    label.toCharArray(

        labelBuf,

        sizeof(labelBuf)

    );


    dtostrf(

        confidenceFraction * 100.0f,

        0,

        1,

        confBuf

    );


    // -------------------------------------------------
    // Publish
    // -------------------------------------------------

    bool okLabel =
        feedLabel.publish(
            labelBuf
        );


    bool okConf =
        feedConfidence.publish(
            confBuf
        );


    if (
        okLabel &&
        okConf
    )
    {

        lastPublishedLabel =
            label;


        lastPublishMs =
            now;


        lastMqttTrafficMs =
            now;


        Serial.print(
            ">> Adafruit IO: "
        );


        Serial.print(
            labelBuf
        );


        Serial.print(
            " @ "
        );


        Serial.print(
            confBuf
        );


        Serial.println(
            "%"
        );

    }

    else
    {

        Serial.println(
            "Adafruit IO publish FAILED."
        );


        mqtt.disconnect();

    }

}


// =====================================================
// MODEL SENSOR CHECK
// =====================================================

#if !defined(EI_CLASSIFIER_SENSOR) || \
    EI_CLASSIFIER_SENSOR != EI_CLASSIFIER_SENSOR_CAMERA

#error "Invalid model for current sensor"

#endif