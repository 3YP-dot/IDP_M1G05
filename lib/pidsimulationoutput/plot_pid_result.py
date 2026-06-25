import pandas as pd
import matplotlib.pyplot as plt

data = pd.read_csv("output.csv")

plt.figure(figsize=(12, 6))

plt.plot(data["time"], data["setpoint_rpm"], label="Setpoint RPM")
plt.plot(data["time"], data["measured_rpm"], label="Measured RPM")
plt.plot(data["time"], data["pwm_output"], label="PWM Output %")

plt.xlabel("Time (s)")
plt.ylabel("Value")
plt.title("PID Motor Speed Control Simulation")
plt.legend()
plt.grid(True)

plt.savefig("pid_result_graph.png", dpi=300)
plt.show()