import datetime
import numpy as np
import time
import csv
import matplotlib.pyplot as plt
import matplotlib.dates as mdates
import pandas as pd

#home thermostat was in cooling mode, and setpoint was at 74 F. So it should not
#let the indoor temp go too far away from 74

#open file and read
datafile = "./IndoorTemperatureData_GainesvilleHome_Nov2020.csv"
dfw = pd.read_csv(datafile,date_parser=True,infer_datetime_format=True)
dfw['DateTime'] = pd.to_datetime(dfw['currenttime (Y,m,d H,M,S)'])
#dfw['DateTime'] = dfw['DateTime'].dt.tz_localize('US/Eastern', ambiguous='infer')
f = [dfw['DateTime'],dfw['T in C']]

data  = pd.concat(f,axis=1)
data.set_index('DateTime', drop=True, append=False, inplace=True) 


''' Low pass filter '''
# low pass filter
T_raw = data['T in C'].to_numpy()
N = T_raw.shape[0]
T_filtered = np.nan*np.ones(N) 
T_filtered[0] = T_raw[0]
a = 0.9
for k in range(0,N-2,1):
    T_filtered[k+1] = a*T_filtered[k] + (1-a)*T_raw[k]

    
dt=1 #minute. This is an assumption, I have not checked
# that every sample was collected precisely at 1 minute interval    
t = np.arange(0,N,1)*dt

fig,ax = plt.subplots(1,1,figsize = (10,4))
ax.plot(t,T_raw,label='measurement')
ax.plot(t,T_filtered,label='filtered')
ax.set_xlabel(" time (minute index)")
ax.legend() 

# plot against actual date/time stamps
fig,axx = plt.subplots(1,1,figsize=(10,4))
axx.plot(data.index,data['T in C'],label='measurement')
axx.plot(data.index,T_filtered,label='filtered')
locator = mdates.AutoDateLocator(minticks=3, maxticks=7)
formatter = mdates.ConciseDateFormatter(locator)
axx.xaxis.set_major_locator(locator)
axx.xaxis.set_major_formatter(formatter)
axx.set_xlabel('Time')
axx.set_ylabel('Temperature (deg C)')
axx.set_title('raw sensor measurements')



''' compare two different filter designs ''' 
T_filt2 = np.nan*np.ones(N)
T_filt2[0] = T_raw[0] 
a2 = 0.5
for k in range(0,N-2,1):
    T_filt2[k+1] = a2*T_filt2[k] + (1-a2)*T_raw[k]
    
fig,ax = plt.subplots(1,1,figsize = (10,4))
ax.plot(t,T_raw,label='measurement')
ax.plot(t,T_filtered,label='filtered - 1')
ax.plot(t,T_filt2,label='filtered - 2')

ax.set_xlabel(" time (minute index)")
ax.legend() 
