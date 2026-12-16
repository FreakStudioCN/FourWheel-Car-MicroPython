from machine import I2C, Pin
from voltage_monitor import VoltageMonitor
from bus_dc_motor import BusDCMotor
from pca9685 import PCA9685
import time, gc


def run():
    b = I2C(0, scl=Pin(9), sda=Pin(10), freq=400000)
    v = VoltageMonitor(pin=4)
    v.update()
    off=bytes((0,0,0,16))*8
    m=None
    try:
        p=PCA9685(b,64)
        m=BusDCMotor(p,4,encoder_pins=((5,6),(7,8),(3,2),(1,0)),pid_params=((0.065,0.48,0),)*4,voltage_monitor=v,startup_brake=False,pwm_frequency=1000,control_period_ms=100,output_limit=(-30,30),feedback_protection={'startup_grace_ms':600,'timeout_ms':500,'pwm_threshold':10,'stop_policy':'all'})
        for label,l,r in (('forward',60,60),('back',-60,-60),('left',45,80),('right',90,60)):
            gc.collect()
            time.sleep_ms(2000)
            m.update()
            if not 5.4<m.get_voltage()<6.6:
                print('supply',m.get_voltage())
                break
            goals=(-l,-l,r,r)
            m.set_target_rpms(goals)
            base=[m.get_encoder_count(i) for i in (1,2,3,4)]
            m.start_all()
            t=time.ticks_ms()
            low=10
            while time.ticks_diff(time.ticks_ms(),t)<2000:
                if m.update():
                    low=min(low,m.get_voltage())
                    if m.get_faults() or not 5.4<m.get_voltage()<6.6:
                        break
                delta=[m.get_encoder_count(i+1)-base[i] for i in range(4)]
                if any(delta[i]*goals[i]<-300 for i in range(4)):
                    break
                time.sleep_ms(10)
            m.stop_all()
            elapsed=time.ticks_diff(time.ticks_ms(),t)
            time.sleep_ms(300)
            delta=[m.get_encoder_count(i+1)-base[i] for i in range(4)]
            print(label,elapsed,delta,low,m.get_faults())
            if m.get_faults() or not 5.4<m.get_voltage()<6.6 or low<5.4 or any(delta[i]*goals[i]<-300 for i in range(4)):
                break
    finally:
        b.writeto_mem(64,6,off)
        print('off',b.readfrom_mem(64,6,32)==off)
        if m:
            m.deinit()
        b.deinit()


if __name__ == "__main__":
    run()
