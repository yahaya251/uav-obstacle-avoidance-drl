"""Read the unmodified SITL logger file after PX4 exits, independently of DDS."""
import hashlib,json,sys
from pathlib import Path
import numpy as np
from pyulog import ULog

def read_ulg(path):
    log=ULog(str(path),message_name_filter_list=["battery_status","vehicle_status","failsafe_flags","vehicle_local_position","trajectory_setpoint"])
    status=log.get_dataset("vehicle_status").data
    t=status["timestamp"]*1e-6
    armed=status["arming_state"]==2
    first,last=t[armed][[0,-1]]
    b=log.get_dataset("battery_status").data
    bt=b["timestamp"]*1e-6
    mask=(bt>=first-.3)&(bt<=last+.3)
    times=np.r_[first,bt[(bt>=first)&(bt<=last)],last]
    flags=log.get_dataset("failsafe_flags").data
    flag_t=flags["timestamp"]*1e-6
    flying=(flag_t>=first)&(flag_t<=last)
    flagged=flag_t[flying & (flags["battery_unhealthy"]!=0)].tolist()
    data=dict(ulog=path.name,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
              armed_first_s=float(first),armed_last_s=float(last),updates=int(mask.sum()),
              longest_gap_s=float(np.max(np.diff(times))),first_s=float(bt[0]),last_s=float(bt[-1]),
              battery_health_flag_s=flagged,health_frames=int(flying.sum()),status_failsafe=int(status["failsafe"][armed].sum()),
              battery_messages=[m.message for m in log.logged_messages if "battery unhealthy" in m.message.lower()],
              parameters={k:v for k,v in log.initial_parameters.items() if k in ("SIM_BAT_ENABLE","BAT1_N_CELLS","SIM_BAT_DRAIN","COM_LOW_BAT_ACT","SIM_BAT_MIN_PCT")})
    for key in ("connected","faults","warning","voltage_v","remaining"):
        val=b[key][mask]
        data[key]=[float(np.min(val)),float(np.max(val))] if len(val) else None
    data["passed"]=bool(data["updates"]>10 and data["health_frames"]>0 and not flagged and
        not data["battery_messages"] and data["longest_gap_s"]<=1.5 and data["connected"]==[1.,1.]
        and data["faults"]==data["warning"]==[0.,0.] and data["voltage_v"][0]>0 and data["status_failsafe"]==0)
    return data

if __name__=="__main__":
    d=Path(sys.argv[1])
    logs=list((d/"px4-work/log").glob("*/*.ulg"))
    if len(logs)!=1:raise RuntimeError("Expected one PX4 recorder file")
    v=read_ulg(logs[0])
    (d/"capture/power.json").write_text(json.dumps(v,indent=2,allow_nan=False)+"\n")
    print("ULog battery",v["passed"],v["updates"],"longest gap",round(v["longest_gap_s"],3))
