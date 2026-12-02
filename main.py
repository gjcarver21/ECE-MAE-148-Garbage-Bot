import sys
from machine import Pin, PWM

# protocol channel -> Pico GPIO pin (change to match wiring)
PINS = {0:15, # twist servo
        1:14} # grip servo
MIN_US, MAX_US = 1000, 2000  #match the servos datasheet
FREQ = 50

pwms = {}
for ch, gp in PINS.items():
  p = PWM(Pin(gp))
  p.freq(FREQ)
  pwms[ch] = p

def set_angle(ch, deg):
  deg = max(0.0, min(180.0, deg))
  us = MIN_US + (MAX_US - MIN_US) * deg / 180.0
  pwms[ch].duty_ns(int(us * 1000))

while True:
  line = sys.stdin.readline().strip()
  if not line:
    continue
  try:
    parts = line.split()
    if parts[0] == 'S':
      set_angle(int(parts[1]), float(parts[2]))
    elif parts[0] == 'P':
      print('PONG')
  except (ValueError, IndexError, KeyError):
    pass # ignore malformed lines
    
