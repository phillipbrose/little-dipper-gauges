# Source: [Grok share URL removed] ("Tachometer Building with MSD Coil and Pico W", 2025-03-22)
import machine
import time
import network
import socket
from ssd1306 import SSD1306_I2C


# Pin setup
tach_pin = machine.Pin(0, machine.Pin.IN)  # 4N28 output to GP0
i2c = machine.I2C(0, scl=machine.Pin(5), sda=machine.Pin(4))  # OLED I2C
oled = SSD1306_I2C(128, 64, i2c)


# WiFi setup
ssid = "CHANGE_ME"
password = "CHANGE_ME"
wlan = network.WLAN(network.STA_IF)
wlan.active(True)
wlan.connect(ssid, password)
while not wlan.isconnected():
    time.sleep(1)
print("Connected to WiFi:", wlan.ifconfig())


# Tachometer variables
pulse_count = 0
last_time = time.ticks_ms()
rpm = 0


# Interrupt handler for pulse counting
def pulse_handler(pin):
    global pulse_count
    pulse_count += 1


tach_pin.irq(trigger=machine.Pin.IRQ_FALLING, handler=pulse_handler)


# Web server function
def web_page(rpm_value):
    html = f"""<html><body><h1>Tachometer</h1><p>RPM: {rpm_value}</p></body></html>"""
    return html


# Main loop
def main():
    global pulse_count, last_time, rpm
    addr = socket.getaddrinfo("0.0.0.0", 80)[0][-1]
    s = socket.socket()
    s.bind(addr)
    s.listen(1)
    print("Web server running on", wlan.ifconfig()[0])


    while True:
        # Calculate RPM every second
        current_time = time.ticks_ms()
        if time.ticks_diff(current_time, last_time) >= 1000:
            rpm = (pulse_count * 60) // 4  # 4 pulses per revolution, 60 seconds per minute
            pulse_count = 0
            last_time = current_time


            # Update OLED
            oled.fill(0)
            oled.text("RPM:", 0, 0)
            oled.text(str(rpm), 0, 10)
            oled.show()


        # Handle web requests
        try:
            cl, addr = s.accept()
            request = cl.recv(1024)
            cl.send("HTTP/1.1 200 OK\nContent-Type: text/html\n\n")
            cl.send(web_page(rpm))
            cl.close()
        except:
            pass


if __name__ == "__main__":
    main()
