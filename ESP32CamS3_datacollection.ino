#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>

// =====================================================
// Freenove ESP32-S3 WROOM CAM / FNK0085
// OV5640 camera
// =====================================================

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
// Wi-Fi Access Point
// =====================================================

const char* AP_SSID = "Your SSID Name"; //Change the name of SSID
const char* AP_PASSWORD = "Your Password"; //Change the password

WebServer server(80);

// =====================================================
// Web Page
// =====================================================

const char webpage[] PROGMEM = R"rawliteral(

<!DOCTYPE html>

<html>

<head>

<meta name="viewport"
      content="width=device-width, initial-scale=1">

<title>ESP32-CAM Dataset Collector</title>

<style>

body {
    font-family: Arial, sans-serif;
    text-align: center;
    margin: 20px;
    background: #f5f5f5;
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

button {
    font-size: 20px;
    padding: 15px 30px;
    margin: 20px;
    cursor: pointer;
}

button:disabled {
    opacity: 0.5;
    cursor: not-allowed;
}

#status {
    font-size: 18px;
    font-weight: bold;
}

#counter {
    font-size: 20px;
}

</style>

</head>

<body>

<h1>ESP32-CAM Dataset Collector</h1>

<img id="camera"
     src=""
     alt="Camera Preview">

<br>

<button id="captureButton"
        onclick="captureImage()">

CAPTURE IMAGE

</button>

<div id="status">
    Starting camera...
</div>

<div id="counter">
    Images captured: 0
</div>

<script>

// =====================================================
// Variables
// =====================================================

let running = true;

let capturing = false;

let imageCount = 0;

let timer = null;

const camera =
    document.getElementById("camera");

const button =
    document.getElementById("captureButton");

const status =
    document.getElementById("status");

const counter =
    document.getElementById("counter");

// =====================================================
// Live Preview
// =====================================================

function updatePreview()
{

    if (!running)
        return;

    const timestamp =
        Date.now();

    camera.src =
        "/capture?preview=" +
        timestamp;

}

// =====================================================
// Start Live Preview
// =====================================================

function startPreview()
{

    running = true;

    status.innerHTML =
        "Live camera";

    updatePreview();

    timer =
        setInterval(
            updatePreview,
            200
        );

}

// =====================================================
// Stop Live Preview
// =====================================================

function stopPreview()
{

    running = false;

    if (timer !== null)
    {
        clearInterval(timer);

        timer = null;
    }

}

// =====================================================
// Capture Image
// =====================================================

async function captureImage()
{

    if (capturing)
        return;

    capturing = true;

    button.disabled = true;

    // ---------------------------------
    // Stop live preview
    // ---------------------------------

    stopPreview();

    status.innerHTML =
        "Capturing image...";

    try
    {

        // ---------------------------------
        // Request a fresh image
        // ---------------------------------

        const response =
            await fetch(
                "/capture?download=" +
                Date.now()
            );

        if (!response.ok)
        {
            throw new Error(
                "Camera capture failed"
            );
        }

        const blob =
            await response.blob();

        // ---------------------------------
        // Create download
        // ---------------------------------

        const url =
            URL.createObjectURL(blob);

        const link =
            document.createElement("a");

        link.href = url;

        imageCount++;

        link.download =
            "esp32cam_" +
            String(imageCount).padStart(3, "0") +
            ".jpg";

        document.body.appendChild(link);

        link.click();

        link.remove();

        URL.revokeObjectURL(url);

        counter.innerHTML =
            "Images captured: " +
            imageCount;

        status.innerHTML =
            "Image captured successfully.";

    }
    catch(error)
    {

        console.log(error);

        status.innerHTML =
            "Capture failed.";

    }

    // ---------------------------------
    // Resume live preview
    // ---------------------------------

    capturing = false;

    button.disabled = false;

    setTimeout(
        startPreview,
        300
    );

}

// =====================================================
// Start
// =====================================================

startPreview();

</script>

</body>

</html>

)rawliteral";

// =====================================================
// Start Camera
// =====================================================

void startCamera()
{

    camera_config_t config;

    config.ledc_channel =
        LEDC_CHANNEL_0;

    config.ledc_timer =
        LEDC_TIMER_0;

    config.pin_d0 =
        Y2_GPIO_NUM;

    config.pin_d1 =
        Y3_GPIO_NUM;

    config.pin_d2 =
        Y4_GPIO_NUM;

    config.pin_d3 =
        Y5_GPIO_NUM;

    config.pin_d4 =
        Y6_GPIO_NUM;

    config.pin_d5 =
        Y7_GPIO_NUM;

    config.pin_d6 =
        Y8_GPIO_NUM;

    config.pin_d7 =
        Y9_GPIO_NUM;

    config.pin_xclk =
        XCLK_GPIO_NUM;

    config.pin_pclk =
        PCLK_GPIO_NUM;

    config.pin_vsync =
        VSYNC_GPIO_NUM;

    config.pin_href =
        HREF_GPIO_NUM;

    config.pin_sccb_sda =
        SIOD_GPIO_NUM;

    config.pin_sccb_scl =
        SIOC_GPIO_NUM;

    config.pin_pwdn =
        PWDN_GPIO_NUM;

    config.pin_reset =
        RESET_GPIO_NUM;

    config.xclk_freq_hz =
        20000000;

    config.pixel_format =
        PIXFORMAT_JPEG;

    // ---------------------------------
    // Camera resolution
    // ---------------------------------

    if (psramFound())
    {

        config.frame_size =
            FRAMESIZE_VGA;

        config.jpeg_quality =
            10;

        config.fb_count =
            2;

        config.grab_mode =
            CAMERA_GRAB_LATEST;

    }
    else
    {

        config.frame_size =
            FRAMESIZE_QVGA;

        config.jpeg_quality =
            12;

        config.fb_count =
            1;

        config.grab_mode =
            CAMERA_GRAB_WHEN_EMPTY;

    }

    // ---------------------------------
    // Initialize camera
    // ---------------------------------

    esp_err_t result =
        esp_camera_init(
            &config
        );

    if (result != ESP_OK)
    {

        Serial.printf(
            "Camera initialization failed: 0x%x\n",
            result
        );

        while (true)
        {
            delay(1000);
        }

    }

    Serial.println(
        "Camera initialized."
    );

}

// =====================================================
// Capture Image
// =====================================================

void handleCapture()
{

    camera_fb_t *fb =
        esp_camera_fb_get();

    if (!fb)
    {

        Serial.println(
            "Camera capture failed."
        );

        server.send(
            500,
            "text/plain",
            "Camera capture failed"
        );

        return;

    }

    // ---------------------------------
    // Tell browser this is a JPEG
    // ---------------------------------

    server.sendHeader(
        "Content-Disposition",
        "attachment; filename=esp32cam.jpg"
    );

    server.sendHeader(
        "Cache-Control",
        "no-cache"
    );

    server.send_P(
        200,
        "image/jpeg",
        (const char*)fb->buf,
        fb->len
    );

    esp_camera_fb_return(fb);

    Serial.println(
        "Image captured."
    );

}

// =====================================================
// Setup
// =====================================================

void setup()
{

    Serial.begin(115200);

    delay(1000);

    Serial.println();
    Serial.println(
        "================================"
    );

    Serial.println(
        " ESP32-CAM Dataset Collector"
    );

    Serial.println(
        "================================"
    );

    // Camera
    startCamera();

    // ---------------------------------
    // Wi-Fi Access Point
    // ---------------------------------

    WiFi.mode(WIFI_AP);

    bool result =
        WiFi.softAP(
            AP_SSID,
            AP_PASSWORD
        );

    if (result)
    {
        Serial.println(
            "Wi-Fi AP started."
        );
    }
    else
    {
        Serial.println(
            "Wi-Fi AP failed."
        );
    }

    Serial.print(
        "Network name: "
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

    // ---------------------------------
    // Web page
    // ---------------------------------

    server.on(
        "/",
        HTTP_GET,
        []()
        {

            server.send(
                200,
                "text/html",
                webpage
            );

        }
    );

    // ---------------------------------
    // Capture
    // ---------------------------------

    server.on(
        "/capture",
        HTTP_GET,
        handleCapture
    );

    server.begin();

    Serial.println(
        "Web server started."
    );

    Serial.println();

    Serial.println(
        "Connect laptop to:"
    );

    Serial.println(
        AP_SSID
    );

    Serial.print(
        "Open http://"
    );

    Serial.println(
        WiFi.softAPIP()
    );

}

// =====================================================
// Main Loop
// =====================================================

void loop()
{

    server.handleClient();

}