#include <Your Zip file.h> //Change the name to your Zip file downloaded from Edge Impulse
#include "edge-impulse-sdk/dsp/image/image.hpp"

#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>

// =====================================================
// ESP32-S3 WROOM CAM - FNK0085 + OV5640
// =====================================================

#define CAMERA_MODEL_FREENOVE_ESP32S3

#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1

#define XCLK_GPIO_NUM      15
#define SIOD_GPIO_NUM       4
#define SIOC_GPIO_NUM       5

#define Y9_GPIO_NUM        16
#define Y8_GPIO_NUM        17
#define Y7_GPIO_NUM        18
#define Y6_GPIO_NUM        12
#define Y5_GPIO_NUM        10
#define Y4_GPIO_NUM         8
#define Y3_GPIO_NUM         9
#define Y2_GPIO_NUM        11

#define VSYNC_GPIO_NUM      6
#define HREF_GPIO_NUM       7
#define PCLK_GPIO_NUM      13


// =====================================================
// EDGE IMPULSE CAMERA SETTINGS
// =====================================================

#define EI_CAMERA_RAW_FRAME_BUFFER_COLS 320
#define EI_CAMERA_RAW_FRAME_BUFFER_ROWS 240
#define EI_CAMERA_FRAME_BYTE_SIZE 3


// =====================================================
// WIFI
// =====================================================

const char* AP_SSID = "Your SSID Name"; //Change the name of SSID
const char* AP_PASSWORD = "Your Password"; //Change the password

WebServer server(80);

WiFiServer streamServer(81);


// =====================================================
// CAMERA MUTEX
// =====================================================

SemaphoreHandle_t cameraMutex;


// =====================================================
// AI RESULT
// =====================================================

String latestLabel = "Starting...";

float latestConfidence = 0.0;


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

    // Two frame buffers help continuous streaming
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

void streamTask(void *parameter);

void handleRoot();

void handleResult();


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
    font-family: Arial, sans-serif;
    text-align: center;
    margin: 20px;
    background: #f2f2f2;
}

h1 {
    font-size: 26px;
}

#camera {
    width: 100%;
    max-width: 640px;
    border: 3px solid #333;
    background: black;
}

#result {
    max-width: 640px;
    margin: 20px auto;
    padding: 20px;
    background: white;
    border-radius: 10px;
}

#label {
    font-size: 34px;
    font-weight: bold;
}

#confidence {
    font-size: 22px;
    margin-top: 10px;
}

#status {
    margin-top: 10px;
    font-size: 16px;
}

button {
    font-size: 20px;
    padding: 12px 25px;
    margin: 15px;
}

</style>

</head>


<body>

<h1>ESP32-CAM AI Vision</h1>


<img id="camera"
     src="http://192.168.4.1:81/stream"
     alt="Camera">


<div id="result">

    <div>Detected:</div>

    <div id="label">
        Starting...
    </div>

    <div id="confidence">
        Confidence: --
    </div>

    <div id="status">
        AI starting...
    </div>

</div>


<script>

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

    }

    catch(error)
    {

        console.log(error);

    }

}


// Update AI result once per second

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

    Serial.begin(115200);

    while (!Serial);

    delay(1000);


    Serial.println();

    Serial.println(
        "================================"
    );

    Serial.println(
        " ESP32-CAM AI + 15 FPS STREAM"
    );

    Serial.println(
        "================================"
    );


    // -------------------------------------------------
    // Allocate Edge Impulse buffer
    // -------------------------------------------------

    snapshot_buf =
        (uint8_t*)malloc(

            EI_CAMERA_RAW_FRAME_BUFFER_COLS *
            EI_CAMERA_RAW_FRAME_BUFFER_ROWS *
            EI_CAMERA_FRAME_BYTE_SIZE

        );


    if (snapshot_buf == nullptr)
    {

        Serial.println(
            "ERROR: Snapshot buffer allocation failed."
        );

        while (true)
        {
            delay(1000);
        }

    }


    Serial.println(
        "AI buffer allocated."
    );


    // -------------------------------------------------
    // Camera mutex
    // -------------------------------------------------

    cameraMutex =
        xSemaphoreCreateMutex();


    if (cameraMutex == NULL)
    {

        Serial.println(
            "ERROR: Camera mutex failed."
        );

        while (true)
        {
            delay(1000);
        }

    }


    // -------------------------------------------------
    // Initialize camera
    // -------------------------------------------------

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


    // -------------------------------------------------
    // Wi-Fi Access Point
    // -------------------------------------------------

    WiFi.mode(
        WIFI_AP
    );


    if (
        !WiFi.softAP(
            AP_SSID,
            AP_PASSWORD
        )
    )
    {

        Serial.println(
            "Wi-Fi AP failed."
        );

        while (true)
        {
            delay(1000);
        }

    }


    Serial.println(
        "Wi-Fi AP started."
    );


    Serial.print(
        "SSID: "
    );

    Serial.println(
        AP_SSID
    );


    Serial.print(
        "IP address: "
    );

    Serial.println(
        WiFi.softAPIP()
    );


    // -------------------------------------------------
    // Main web server
    // -------------------------------------------------

    server.on(
        "/",
        HTTP_GET,
        handleRoot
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


    // -------------------------------------------------
    // Stream server
    // -------------------------------------------------

    streamServer.begin();


    Serial.println(
        "Stream server started on port 81."
    );


    // -------------------------------------------------
    // Start stream task
    // -------------------------------------------------

    xTaskCreatePinnedToCore(

        streamTask,

        "CameraStream",

        8192,

        NULL,

        1,

        NULL,

        0

    );


    Serial.println(
        "Camera stream task started."
    );


    // -------------------------------------------------
    // Start AI
    // -------------------------------------------------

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
    // Handle webpage / AI result requests
    // -------------------------------------------------

    server.handleClient();


    // -------------------------------------------------
    // Give web server a little time
    // -------------------------------------------------

    delay(2);


    // -------------------------------------------------
    // Edge Impulse inference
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
    // Capture camera image for AI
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
    // Run Edge Impulse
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


    // -------------------------------------------------
    // Process classification
    // -------------------------------------------------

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
    // Update webpage result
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

#endif

}


// =====================================================
// CAMERA STREAM TASK
// =====================================================

void streamTask(void *parameter)
{

    WiFiClient client;


    while (true)
    {

        // -------------------------------------------------
        // Wait for browser connection
        // -------------------------------------------------

        if (!client || !client.connected())
        {

            client =
                streamServer.available();


            if (client)
            {

                Serial.println(
                    "Stream client connected."
                );


                client.println(
                    "HTTP/1.1 200 OK"
                );

                client.println(
                    "Content-Type: multipart/x-mixed-replace; boundary=frame"
                );

                client.println(
                    "Cache-Control: no-cache"
                );

                client.println(
                    "Access-Control-Allow-Origin: *"
                );

                client.println();

            }

            else
            {

                vTaskDelay(
                    pdMS_TO_TICKS(10)
                );

                continue;

            }

        }


        // -------------------------------------------------
        // Capture camera frame
        // -------------------------------------------------

        if (
            xSemaphoreTake(
                cameraMutex,
                pdMS_TO_TICKS(100)
            ) != pdTRUE
        )
        {

            vTaskDelay(
                pdMS_TO_TICKS(5)
            );

            continue;

        }


        camera_fb_t *fb =
            esp_camera_fb_get();


        if (!fb)
        {

            xSemaphoreGive(
                cameraMutex
            );


            Serial.println(
                "Stream camera capture failed."
            );


            vTaskDelay(
                pdMS_TO_TICKS(20)
            );

            continue;

        }


        // -------------------------------------------------
        // Send JPEG
        // -------------------------------------------------

        bool writeOK = true;


        if (
            client.connected()
        )
        {

            client.print(
                "--frame\r\n"
            );

            client.print(
                "Content-Type: image/jpeg\r\n"
            );

            client.print(
                "Content-Length: "
            );

            client.print(
                fb->len
            );

            client.print(
                "\r\n\r\n"
            );


            size_t written =
                client.write(
                    fb->buf,
                    fb->len
                );


            if (
                written != fb->len
            )
            {

                writeOK =
                    false;

            }


            client.print(
                "\r\n"
            );

        }

        else
        {

            writeOK =
                false;

        }


        // -------------------------------------------------
        // Release camera buffer
        // -------------------------------------------------

        esp_camera_fb_return(
            fb
        );


        xSemaphoreGive(
            cameraMutex
        );


        if (!writeOK)
        {

            client.stop();

            Serial.println(
                "Stream client disconnected."
            );

            continue;

        }


        // -------------------------------------------------
        // ~15 FPS
        // -------------------------------------------------

        vTaskDelay(
            pdMS_TO_TICKS(66)
        );

    }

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
            "Camera init failed with error 0x%x\n",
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
    // Convert JPEG to RGB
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
    // Resize using the same pipeline
    // as the working Edge Impulse example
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

        ei::image::processing::crop_and_interpolate_rgb888(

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

            (

                snapshot_buf[pixel_ix + 2]
                << 16

            )

            +

            (

                snapshot_buf[pixel_ix + 1]
                << 8

            )

            +

            snapshot_buf[pixel_ix];


        out_ptr_ix++;

        pixel_ix += 3;

        pixels_left--;

    }


    return 0;

}


// =====================================================
// MODEL SENSOR CHECK
// =====================================================

#if !defined(EI_CLASSIFIER_SENSOR) || \
    EI_CLASSIFIER_SENSOR != EI_CLASSIFIER_SENSOR_CAMERA

#error "Invalid model for current sensor"

#endif