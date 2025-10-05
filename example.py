import sys, time

from modbus_scale_client import modbus_scale_client

HOST = "192.168.1.50"
client = modbus_scale_client.ModbusScaleClient(host=HOST)

print("[INFO] Starting reading...")

while True:
    try:
        weight = client.read()
        weight = "{:8.1f}".format(weight)
        
        if client.server_exists() == True and \
            client.broker_exists() == True:
            
            print("[REAL] Scale weight = %sg" % weight)
        
        elif client.server_exists() == True and \
            client.broker_exists() == False:
            
            print("[ERROR] No broker detected")
        
        else:
            print("[FAKE] Scale weight = %sg" % weight)
        
        time.sleep(1)
    
    except (KeyboardInterrupt, SystemExit):
        print("[INFO] Stopping reading...")
        sys.exit()

