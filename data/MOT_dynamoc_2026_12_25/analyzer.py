import numpy as np 
import matplotlib.pyplot as plt 
from scipy.optimize import curve_fit   

def fitf(t, N0, A, tau, delay):
    return N0 + A*(1-np.exp(-np.maximum(t-delay, 0)/tau))

### data load

# led off
filename = r"data\MOT_dynamoc_2026_12_25\led_off.csv"
sum1_off, sum2_off, sum3_off = np.loadtxt(
    filename,
    delimiter=',',
    skiprows=1,
    usecols=(0, 1, 2),
    unpack=True
)
sum2_off *= -1

# graphic for led off
fig, ax = plt.subplots(figsize=(14, 6))
ax.set_title("data for led off")
ax.plot(sum2_off, '-o')
borders_off = [(384, 610), (674, 887), (952, 1153), (1230, 1439), (1519, 1781)]

# led on
filename = r"data\MOT_dynamoc_2026_12_25\led_on.csv"
sum1_on, sum2_on, sum3_on = np.loadtxt(
    filename,
    delimiter=',',
    skiprows=1,
    usecols=(0, 1, 2),
    unpack=True
)
sum2_on *= -1

# full graphic for led on
fig1, ax1 = plt.subplots(figsize=(14, 6))
ax1.set_title("data for led on")
ax1.plot(sum2_on, '-o')
borders_on = [(39, 174), (222, 351), (400, 534), (592, 736), (787, 979)]


### data analytics

# led off
tau_off = []
N0A_off = []
Atau_off = []
for i in range(5):
    left_border, right_border = borders_off[i]
    signal = sum2_off[left_border:right_border]
    t_range = np.arange(len(signal))*120e-3
    p0 = [signal[0], signal[-1]-signal[0], 1.0, 0.]
    popt, pcov = curve_fit(fitf, t_range, signal, p0=p0)
    N0, A, tau, delay = popt
    tau_off.append(tau)
    N0A_off.append(N0+A)
    Atau_off.append(A/tau)
    ax.plot(np.arange(left_border, right_border), fitf(t_range, *popt), 'r', linewidth=2)

print(f"mean tau for led off = {np.mean(np.array(tau_off))} s")
print(f"mean N0+A for led off = {np.mean(np.array(N0A_off))} ")
print(f"mean A/tau for led off = {np.mean(np.array(Atau_off))}")

# led on
tau_on = []
N0A_on = []
Atau_on = []
for i in range(5):
    left_border, right_border = borders_on[i]
    signal = sum2_on[left_border:right_border]
    t_range = np.arange(len(signal))*120e-3
    p0 = [signal[0], signal[-1]-signal[0], 1.0, 0.]
    popt, pcov = curve_fit(fitf, t_range, signal, p0=p0)
    N0, A, tau, delay = popt
    tau_on.append(tau)
    N0A_on.append(N0+A)
    Atau_on.append(A/tau)
    ax1.plot(np.arange(left_border, right_border), fitf(t_range, *popt), 'r', linewidth=2)

print(f"mean tau for led on = {np.mean(np.array(tau_on))} s")
print(f"mean N0+A for led on = {np.mean(np.array(N0A_on))} ")
print(f"mean A/tau for led on = {np.mean(np.array(Atau_on))}")


plt.show()