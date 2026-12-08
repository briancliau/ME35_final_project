from machine import Pin
import time
a = Pin(14, Pin.OUT, value=0); b = Pin(27, Pin.OUT, value=0)
a.on()
b.off()
