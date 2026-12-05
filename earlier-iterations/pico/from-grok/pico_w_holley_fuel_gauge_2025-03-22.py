# Source: [Grok share URL removed] ("Fuel Level Monitoring with Pico W", 2025-03-22)
import network
import socket
import time
from machine import ADC, Pin


# Initialize ADC on GP26
fuel_sensor = ADC(Pin(26))


# Wi-Fi credentials
SSID = "CHANGE_ME"
PASSWORD = "CHANGE_ME"


# Connect to Wi-Fi
wlan = network.WLAN(network.STA_IF)
wlan.active(True)
wlan.connect(SSID, PASSWORD)
while not wlan.isconnected():
    time.sleep(1)
print("Connected to Wi-Fi:", wlan.ifconfig())


# HTML with graphical gauge (using Canvas for analog look)
html = """<!DOCTYPE html>
<html>
<head>
    <title>Fuel Level</title>
    <meta http-equiv="refresh" content="3"> <!-- Refresh every 3 seconds -->
    <style>
        canvas { border: 1px solid black; }
    </style>
</head>
<body>
    <h1>Fuel Level</h1>
    <canvas id="fuelGauge" width="200" height="200"></canvas>
    <p>Fuel Level: <span id="fuelValue">{}</span>%</p>
    <script>
        function drawGauge(value) {
            var canvas = document.getElementById("fuelGauge");
            var ctx = canvas.getContext("2d");
            var centerX = canvas.width / 2;
            var centerY = canvas.height / 2;
            var radius = 80;


            // Clear canvas
            ctx.clearRect(0, 0, canvas.width, canvas.height);


            // Draw gauge background (full circle)
            ctx.beginPath();
            ctx.arc(centerX, centerY, radius, 0.75 * Math.PI, 2.25 * Math.PI);
            ctx.lineWidth = 10;
            ctx.strokeStyle = "#ddd";
            ctx.stroke();


            // Draw fuel level (arc based on percentage)
            var angle = 0.75 * Math.PI + (value / 100) * 1.5 * Math.PI;
            ctx.beginPath();
            ctx.arc(centerX, centerY, radius, 0.75 * Math.PI, angle);
            ctx.strokeStyle = "#00f";
            ctx.stroke();


            // Draw needle
            var needleAngle = 0.75 * Math.PI + (value / 100) * 1.5 * Math.PI;
            ctx.beginPath();
            ctx.moveTo(centerX, centerY);
            ctx.lineTo(centerX + radius * Math.cos(needleAngle), centerY + radius * Math.sin(needleAngle));
            ctx.strokeStyle = "#f00";
            ctx.lineWidth = 2;
            ctx.stroke();


            // Labels
            ctx.font = "12px Arial";
            ctx.fillText("E", centerX - radius - 10, centerY + 10);
            ctx.fillText("F", centerX + radius + 5, centerY + 10);
        }
        drawGauge({});
    </script>
</body>
</html>"""


# Function to read fuel level
def read_fuel_level():
    # Read ADC value (0-65535)
    adc_value = fuel_sensor.read_u16()
    # Scale to voltage (0-3.3V)
    voltage = adc_value * 3.3 / 65535
    # Map voltage to percentage (adjust based on calibration)
    min_voltage = 0.5  # Empty tank voltage
    max_voltage = 2.8  # Full tank voltage
    fuel_percent = (voltage - min_voltage) / (max_voltage - min_voltage) * 100
    # Clamp to 0-100%
    fuel_percent = max(0, min(100, fuel_percent))
    return round(fuel_percent)


# Set up web server
addr = socket.getaddrinfo('0.0.0.0', 80)[0][-1]
s = socket.socket()
s.bind(addr)
s.listen(1)
print("Web server running on:", wlan.ifconfig()[0])


# Main loop
while True:
    try:
        cl, addr = s.accept()
        request = cl.recv(1024).decode()
        fuel_level = read_fuel_level()
        response = html.format(fuel_level, fuel_level)
        cl.send('HTTP/1.0 200 OK\r\nContent-type: text/html\r\n\r\n')
        cl.send(response)
        cl.close()
    except OSError as e:
        cl.close()
        print("Connection closed")
