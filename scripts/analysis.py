#!/usr/bin/env python3

#
# @file   analysis.py
# @brief  Plotting and analysis tool to determine IMU parameters.
# @author Russell Buchanan
#
# Each noise term is fitted only on the part of the curve that has that term's slope:
#   white noise       slope -1/2, line read at tau = 1 s  -> noise density
#   random walk       slope +1/2, line read at tau = 3 s  -> random walk
#   bias instability  lowest point of the curve
# If the curve never shows a term's slope, the term is reported as an approximate upper limit instead of a fit.

import argparse
import csv
import os

import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import curve_fit

# Settings chosen with simulated 19.7 h recordings of known noise (8 recordings x 6 axes):
# white noise within +1.8%, random walk found on 42/48 axes and within -14..+24% of the true value.
WN_SLOPE_TOLERANCE = 0.05     # accepted distance from slope -1/2 (short tau: low scatter)
RW_SLOPE_TOLERANCE = 0.15     # accepted distance from slope +1/2 (long tau: more scatter)
SLOPE_WINDOW_DECADES = 0.4    # local slope is fitted over +-this many decades of tau
MIN_REGION_DECADES = 0.3      # shortest stretch of the curve (in decades of tau) accepted for a fit
MIN_BLOCKS = 10               # points averaged from fewer independent blocks are too noisy to use
BOUND_MIN_BLOCKS = 30         # random-walk limit: only points averaged from at least this many blocks
BIAS_INSTABILITY_SCALE = np.sqrt(2 * np.log(2) / np.pi)   # curve floor = 0.664 * bias instability coefficient


def line_func(x, m, b):
	return m * x + b

def get_intercept(x, y, m, b):

	logx = np.log(x)
	logy = np.log(y)
	coeffs, _ = curve_fit(line_func, logx, logy, bounds=([m, -np.inf], [m + 0.001, np.inf]))
	poly = np.poly1d(coeffs)
	yfit = lambda x: np.exp(poly(np.log(x)))

	return yfit(b), yfit


def relative_error(blocks):
	"""Approximate 1-sigma relative error of an Allan deviation averaged from this many blocks."""
	return 1 / np.sqrt(2 * np.maximum(blocks - 1, 1))


def low_ratio(blocks):
	"""Estimate / true value that a random-walk-dominated point falls below only ~0.5% of the time.
	From simulation; random walk scatters the most of the noise types, so this is the conservative case."""
	return 1 - 2.1 / np.sqrt(blocks)


def local_slope(tau, sigma, blocks):
	"""Slope of log(sigma) vs log(tau) around each point: least squares over +-SLOPE_WINDOW_DECADES,
	weighting each point by its precision so the few-block points at long tau count less."""
	logt, logs = np.log10(tau), np.log10(sigma)
	weights = 1 / relative_error(blocks)
	slopes = np.empty(len(tau))
	for i in range(len(tau)):
		window = np.abs(logt - logt[i]) <= SLOPE_WINDOW_DECADES
		window[max(0, i - 1):i + 2] = True
		slopes[i] = np.polyfit(logt[window], logs[window], 1, w=weights[window])[0]
	return slopes


def longest_region(tau, ok):
	"""Mask of the longest run (in decades of tau) of consecutive points where ok is True."""
	best, best_span, start = None, 0.0, None
	for i, flag in enumerate(np.append(ok, False)):
		if flag and start is None:
			start = i
		elif not flag and start is not None:
			span = np.log10(tau[i - 1] / tau[start])
			if span > best_span:
				best, best_span = (start, i), span
			start = None
	mask = np.zeros(len(tau), bool)
	if best is not None and best_span >= MIN_REGION_DECADES:
		mask[best[0]:best[1]] = True
	return mask


def analyse_axis(tau, sigma, blocks, wn_range=None, rw_range=None):
	"""Noise terms of one axis. Each term is (value, status, detail, fit line or None, mask of points used)."""
	valid = blocks >= MIN_BLOCKS
	slope = local_slope(tau, sigma, blocks)
	i_min = np.flatnonzero(valid)[np.argmin(sigma[valid])]
	tau_max = tau[valid].max()

	# white noise: slope -1/2, left of the minimum
	if wn_range:
		wn = valid & (tau >= wn_range[0]) & (tau <= wn_range[1])
	else:
		wn = longest_region(tau, valid & (tau <= tau[i_min]) & (np.abs(slope + 0.5) <= WN_SLOPE_TOLERANCE))
	if wn.any():
		value, line = get_intercept(tau[wn], sigma[wn], -0.5, 1.0)
		white = (value, "measured", f"fit {tau[wn].min():.3g}-{tau[wn].max():.3g} s, mean slope {slope[wn].mean():+.2f}", line, wn)
	else:
		i1 = np.flatnonzero(valid)[np.argmin(np.abs(np.log(tau[valid])))]
		white = (sigma[i1] * np.sqrt(tau[i1]), "upper limit", "no -1/2 region; sigma*sqrt(tau) near 1 s", None, wn)

	# random walk: slope +1/2, right of the minimum
	if rw_range:
		rw = valid & (tau >= rw_range[0]) & (tau <= rw_range[1])
	else:
		rw = longest_region(tau, valid & (tau >= tau[i_min]) & (np.abs(slope - 0.5) <= RW_SLOPE_TOLERANCE))
	if rw.any():
		value, line = get_intercept(tau[rw], sigma[rw], 0.5, 3.0)
		walk = (value, "measured", f"fit {tau[rw].min():.3g}-{tau[rw].max():.3g} s, mean slope {slope[rw].mean():+.2f}", line, rw)
	else:
		# the random walk alone cannot exceed the whole curve: K <= sigma * sqrt(3 / tau) at every tau;
		# each point is raised to its worst-case scatter so scatter rarely pushes the limit too low
		use = blocks >= BOUND_MIN_BLOCKS
		limit = sigma[use] / low_ratio(blocks[use]) * np.sqrt(3 / tau[use])
		walk = (limit.min(), "upper limit", f"no +1/2 region up to {tau_max:.3g} s; approx. limit from sigma*sqrt(3/tau)", None, rw)

	# bias instability: the minimum counts only if the curve has levelled off or turned up after it
	after = valid & (tau > tau[i_min])
	levelled = after.any() and np.log10(tau[after].max() / tau[i_min]) >= 0.1 and slope[after].mean() >= -RW_SLOPE_TOLERANCE
	floor = (sigma[i_min], "measured" if levelled else "upper limit",
			 f"minimum at {tau[i_min]:.3g} s" + ("" if levelled else ", curve still falling"), None, None)

	return {"white": white, "walk": walk, "floor": floor, "i_min": i_min, "valid": valid}


# Round dots spaced wide enough to stay visibly dotted when the plot is shrunk to page width
DOTTED = dict(linewidth=3, linestyle=(0, (0.1, 2.5)), dash_capstyle="round")


def report(name, units, tau, data, blocks, args):
	"""Print, plot and return the worst-axis noise density and random walk for one sensor."""
	axes = [analyse_axis(tau, data[:, a], blocks, args.wn_range, args.rw_range) for a in range(3)]
	white_name, white_unit, floor_unit, walk_name, walk_unit, hour_scale = units

	print(f"{name.upper()}:")
	for label, r in zip("XYZ", axes):
		v, status, detail = r["white"][:3]
		print(f"{label} {white_name}: {v: .3g} {white_unit} {v * 60: .3g} {white_unit.replace('(s)', '(hr)')}   [{status}: {detail}]")
	for label, r in zip("XYZ", axes):
		v, status, detail = r["floor"][:3]
		print(f"{label} Bias Instability: {v: .3g} {floor_unit} {v * hour_scale: .4g} {floor_unit.replace('s', 'hr')}"
			  f"   [{status}: {detail}; coefficient B = {v / BIAS_INSTABILITY_SCALE:.3g}]")
	for label, r in zip("XYZ", axes):
		v, status, detail = r["walk"][:3]
		print(f"{label} {walk_name}: {v: .3g} {walk_unit}   [{status}: {detail}]")

	fig = plt.figure(num=name, dpi=90, figsize=(16, 9))
	for label, colour, r, a in zip("XYZ", "rgb", axes, range(3)):
		valid = r["valid"]
		plt.loglog(tau[valid], data[valid, a], colour + "-", label=label)
		if (~valid).any():
			plt.loglog(tau[~valid], data[~valid, a], colour, alpha=0.6, **DOTTED)
		for key, tau_read, marker in (("white", 1.0, "o"), ("walk", 3.0, "*")):
			v, status, _, line, mask = r[key]
			if line is not None:
				plt.loglog(tau, line(tau), "m-" if key == "white" else "y-", linewidth=0.8)
				plt.loglog(tau[mask], line(tau[mask]), "m-" if key == "white" else "y-", linewidth=3)
			plt.loglog(tau_read, v, colour + (marker if status == "measured" else "v"), markersize=15,
					   fillstyle="full" if status == "measured" else "none")
		v, status = r["floor"][:2]
		plt.loglog(tau[r["i_min"]], v, colour + "^", markersize=15, fillstyle="full" if status == "measured" else "none")
	plt.plot([], [], "m-", linewidth=3, label="White noise fit (thick: points used)")
	plt.plot([], [], "y-", linewidth=3, label="Random walk fit (thick: points used)")
	plt.plot([], [], "kv", fillstyle="none", markersize=12, label="Open marker: upper limit, not measured")
	if any((~r["valid"]).any() for r in axes):
		plt.plot([], [], "k", alpha=0.6, label=f"Fewer than {MIN_BLOCKS} blocks (not used)", **DOTTED)
	plt.title(name, fontsize=30)
	plt.ylabel(f"Allan Deviation {floor_unit}", fontsize=30)
	plt.xlabel("Period (s)", fontsize=30)
	plt.legend(fontsize=18)
	plt.grid(True, which="both", alpha=0.4)
	plt.tight_layout()
	fig.savefig(f"{name.lower()}.png", dpi=200, bbox_inches="tight")
	if args.show:
		plt.show()
	plt.close(fig)

	# Kalibr gets the worst axis, as before
	worst = lambda key: max(((r[key][0], r[key][1], label) for label, r in zip("XYZ", axes)), key=lambda t: t[0])
	return worst("white"), worst("walk")


def main():
	parser = argparse.ArgumentParser()

	parser.add_argument('--data', metavar='STR', type=str,
						help='deviation.csv written by allan_node')

	parser.add_argument('--config', metavar='STR', type=str,
						help="config.yaml of allan_node (topic, publish_rate) or a yaml with imu_topic and imu_rate; "
							 "without it, the topic and measured rate are read from deviation_info.yaml next to --data")

	parser.add_argument("--skip", type=int, default=1)

	parser.add_argument("--wn-range", type=float, nargs=2, metavar=("TAU_MIN", "TAU_MAX"),
						help="fit white noise on this tau range (s) instead of finding the -1/2 region")

	parser.add_argument("--rw-range", type=float, nargs=2, metavar=("TAU_MIN", "TAU_MAX"),
						help="fit random walk on this tau range (s) instead of finding the +1/2 region")

	parser.add_argument("--show", action="store_true", help="also display the plots")

	args = parser.parse_args()

	# Kalibr's rostopic / update_rate: --config, else what allan_node measured, else placeholders to edit by hand
	rostopic = "/sensors/imu"
	update_rate = 400.0
	rate_source = None
	info_path = os.path.join(os.path.dirname(os.path.abspath(args.data)), "deviation_info.yaml")
	if args.config:
		import yaml #pip install pyyaml
		with open(args.config, "r") as stream:
			config = yaml.safe_load(stream)
		if "allan_node" in config:
			params = config["allan_node"]["ros__parameters"]
			rostopic, update_rate = params["topic"], float(params["publish_rate"])
		else:
			rostopic, update_rate = config["imu_topic"], config["imu_rate"]
		rate_source = f"from {args.config}"
	elif os.path.exists(info_path):
		import yaml #pip install pyyaml
		with open(info_path, "r") as stream:
			info = yaml.safe_load(stream)
		rostopic, update_rate = info["rostopic"], float(info["update_rate"])
		rate_source = "measured by allan_node"

	# columns: tau, accel x/y/z, gyro x/y/z, [number of blocks - absent in older files]
	rows = []
	with open(args.data) as input_file:
		for counter, row in enumerate(csv.reader(input_file, delimiter=','), start=1):
			if counter % args.skip == 0:
				rows.append([float(v) for v in row])
	width = min(len(r) for r in rows)
	table = np.array([r[:width] for r in rows])
	period = table[:, 0]
	acceleration = table[:, 1:4]
	rotation_rate = table[:, 4:7]
	if width > 7:
		blocks = table[:, 7]
	else:
		print("No block counts in this file (older format): all points weighted equally, limits not widened for scatter.")
		blocks = np.full(len(period), 1e12)

	accel_white, accel_walk = report("Acceleration", ("Velocity Random Walk", "m/s/sqrt(s)", "m/s^2", "Accel Random Walk",
										 "m/s^2/sqrt(s)", 3600 * 3600), period, acceleration, blocks, args)
	gyro_white, gyro_walk = report("Gyro", ("Angle Random Walk", "deg/sqrt(s)", "deg/s", "Rate Random Walk",
								   "deg/s/sqrt(s)", 3600), period, rotation_rate, blocks, args)

	note = lambda worst: f"# worst axis {worst[2]}: {worst[1]}"
	with open("imu.yaml", "w") as yaml_file:
		yaml_file.write("# Values from a static recording are optimistic (no scale-factor or temperature effects).\n"
						"# The Kalibr IMU noise model wiki suggests inflating them, by 10x or more for low-cost MEMS IMUs.\n\n")
		yaml_file.write("#Accelerometer\n")
		yaml_file.write(f"accelerometer_noise_density: {accel_white[0]!r} {note(accel_white)}\n")
		yaml_file.write(f"accelerometer_random_walk: {accel_walk[0]!r} {note(accel_walk)}\n")
		yaml_file.write("\n")
		yaml_file.write("#Gyroscope\n")
		# Convert back to radians here
		yaml_file.write(f"gyroscope_noise_density: {gyro_white[0] * np.pi / 180!r} {note(gyro_white)}\n")
		yaml_file.write(f"gyroscope_random_walk: {gyro_walk[0] * np.pi / 180!r} {note(gyro_walk)}\n")
		yaml_file.write("\n")
		if rate_source:
			yaml_file.write("rostopic: " + repr(rostopic) + " \n")
			yaml_file.write("update_rate: " + repr(update_rate) + " # " + rate_source + "\n")
		else:
			yaml_file.write("rostopic: " + repr(rostopic) + " #Make sure this is correct\n")
			yaml_file.write("update_rate: " + repr(update_rate) + " #Make sure this is correct\n")
		yaml_file.write("\n")

	print("Writing Kalibr imu.yaml file.")


if __name__ == "__main__":
	main()
