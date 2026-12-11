# Proposal: `on()` and `off()` as the gate of one output

Prototype implementation on top of RFC zephyrproject-rtos/zephyr#89124 at head `47692e7d524`.
LLM assisted.

## 1. Summary

The clock management RFC has two ways to turn a clock on and off, and they overlap. Clock states configure every clock in the tree, which includes turning producers such as a PLL on and off, and `clock_management_request_state()` arbitrates between consumers. `clock_management_on()` and `clock_management_off()` walk from an output to the root of the tree and call the `on_off` function of each clock on the way. The two paths keep no common record.

This report proposes to give each path one job:

- `clock_management_on()` and `clock_management_off()` turn the gate of one output on and off, and nothing above it. They never sleep, and they are legal in an interrupt handler and with a spinlock held in every configuration.
- Everything above that gate is only configured using clock states and `clock_management_request_state()`, as the RFC has it today.

The consumer API and the clock driver API do not change.

The proposal was tested with a port of the Silicon Labs xG24 family to clock management. The ADC driver of that port turns its clock off in its interrupt handler with device runtime PM, and the test for this passes on hardware with and without `CONFIG_LOG`. With the `off()` from the RFC the same test stops at an assertion in `k_mutex_lock()` when `CONFIG_LOG=y`.

This slightly decreases flash size, and decreases execution time of `clock_control_on()` by a lot.

## 2. The problem

### 2.1 What `on()` and `off()` do at the RFC head

`clock_management_on()` takes the subsystem lock and walks from the output to the root of the clock tree. It calls the `on_off` function of each clock on the way. `clock_management_off()` does the same walk to turn the clocks off. With `CONFIG_CLOCK_MANAGEMENT_RUNTIME` each clock counts its users, and a clock is turned off when its last user leaves.

**The context depends on the configuration.** With `CONFIG_LOG=y` the subsystem lock is a mutex, because the subsystem logs with the lock held. Without `CONFIG_LOG` it is a spinlock. A device driver with `PM_DEVICE_ISR_SAFE` runs its power management action with a spinlock held, and often in an interrupt handler: the action that suspends the device runs when the last transfer completes. Such a driver must turn its clock off there, and with the mutex that is not legal. A ztest build has `CONFIG_LOG=y` unless the test turns it off, so a driver test for such a device fails by default.

**In static mode `off()` turns off clocks that other consumers use.** Without `CONFIG_CLOCK_MANAGEMENT_RUNTIME` there is no count, and the walk turns off each producer above the output. The RFC documentation names this "a dangerous operation".

**The walk and the states do not know of each other.** A clock state turns a producer on or off through the `configure` function of its driver. For example, the LPC55 PLL driver of the RFC powers the PLL in `configure`. The user count is changed only by `on()` and `off()`. A producer that a state turned on has a count of zero, and `clock_management_disable_unused()` turns it off.

**The walk has defects on a real clock tree.** It stops with `-ENOSYS` at the first clock without an `on_off` function, which is each multiplexer, divider and fixed source. With `RUNTIME` it can return the index of a multiplexer parent as a positive value on success. The user counts do not follow a multiplexer when a state switches it. Section 3.4 comes back to these.

### 2.2 What the RFC already has for producers

The driver example in the RFC documentation does not call `on()` or `off()`. Its power management action calls `clock_management_request_state()` with the `sleep` state in suspend and with the `default` state in resume. With `RUNTIME`, each clock domain counts the requests for its states, and a state stays applied while a consumer needs it. No driver in the RFC branch calls `on()` or `off()`.

So the RFC has a complete mechanism for the shared part of the tree, it is only missing a call that a driver can make in an interrupt handler to gate its own clock.

## 3. The proposed change

### 3.1 The gate of an output

In devicetree a clock output is a child node of the clock that drives it:

```dts
adc_gate: clock-gate {
	compatible = "vnd,clock-gate";
	input = <&adc_mux>;
	#clock-cells = <0>;

	adc_out: clock-output {
		compatible = "clock-output";
		#clock-cells = <0>;
	};
};
```

The proposal defines the **gate of an output** as that parent node, if no other clock takes the node as its input. In the example `adc_gate` is the gate of `adc_out`. If a divider had `input = <&adc_gate>`, then `adc_gate` would be a shared clock and `adc_out` would have no gate.

The build knows this from devicetree, so it costs no code. Each output stores a pointer to its gate, or a null pointer.

### 3.2 Consumer calls

| Call | What it does | May sleep | Legal in an interrupt handler or with a spinlock held |
|---|---|---|---|
| `clock_management_on()` | Calls `on_off` of the gate of the output. Does nothing if the output has no gate. | no | yes |
| `clock_management_off()` | The reverse | no | yes |
| `clock_management_request_state()` | Unchanged: applies the clock states of the request, which configure the clocks above the gate | as in the RFC | as in the RFC |

`on()` and `off()` take a spinlock of their own, with the key in a local variable. They do not take the subsystem lock. With `RUNTIME` the gate has a user count, for an output with more than one consumer. Without `RUNTIME` there is no count, as in the RFC, and the effect is limited to the one gate.

The general contract for a driver stays as the RFC documentation has it: the power management action calls only `clock_management_request_state()`. The `sleep` state of the device turns its gate off through the `configure` function of the gate, and the `default` state turns it on again.

```c
/* Power management action that runs in a thread: unchanged from the RFC */
case PM_DEVICE_ACTION_RESUME:
	ret = clock_management_request_state(config->clk, CLOCK_MANAGEMENT_STATE_DEFAULT);
	break;
case PM_DEVICE_ACTION_SUSPEND:
	ret = clock_management_request_state(config->clk, CLOCK_MANAGEMENT_STATE_SLEEP);
	break;
```

`on()` and `off()` are for a driver with `PM_DEVICE_ISR_SAFE`, whose action cannot call `request_state()`. Such a driver requests its `default` state in its init function and its `sleep` state in its deinit function, which run in a thread. Its action calls only `on()` and `off()`:

```c
static int vnd_adc_pm_action(const struct device *dev, enum pm_device_action action)
{
	const struct vnd_adc_config *config = dev->config;

	/* Can run in an interrupt handler and with a spinlock held */
	switch (action) {
	case PM_DEVICE_ACTION_RESUME:
		return clock_management_on(config->clk, config->clk_out);
	case PM_DEVICE_ACTION_SUSPEND:
		return clock_management_off(config->clk, config->clk_out);
	default:
		return -ENOTSUP;
	}
}

static int vnd_adc_init(const struct device *dev)
{
	const struct vnd_adc_config *config = dev->config;
	int ret;

	/* Runs in a thread: configure the clocks above the gate and keep them on */
	ret = clock_management_request_state(config->clk, CLOCK_MANAGEMENT_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	return pm_device_driver_init(dev, vnd_adc_pm_action);
}

static int vnd_adc_deinit(const struct device *dev)
{
	const struct vnd_adc_config *config = dev->config;
	int ret;

	ret = pm_device_driver_deinit(dev, vnd_adc_pm_action);
	if (ret < 0) {
		return ret;
	}

	/* Runs in a thread: let go of the clocks above the gate */
	return clock_management_request_state(config->clk, CLOCK_MANAGEMENT_STATE_SLEEP);
}

PM_DEVICE_DT_INST_DEFINE(0, vnd_adc_pm_action, PM_DEVICE_ISR_SAFE);
```

A device uses one of the two forms for its gate. A gate driver that serves both kinds of device implements `configure` and `on_off`.

### 3.3 Clock drivers

The clock driver API does not change. The contract of one callback becomes narrower: the subsystem calls `on_off` only for a clock that has clock outputs as its only dependents, with a spinlock held. The function must not sleep and must not log. A clock that other clocks depend on must be turned on and off by its `configure` function using a state request.

`clock_management_disable_unused()` turns off the gates of the outputs that no consumer has turned on. It leaves all other clocks alone, because they belong to the states.

### 3.4 What the change removes

The change is two commits on the RFC head. The first one is a correction in the devicetree script that the gate rule needs: the generated list of the clocks that depend on a node also held the `clock-state` nodes that configure it.

The second removes the walk in `on()` and `off()`, and with it the three defects of the walk that section 2.1 lists.

The clock management tests of the RFC pass on `native_sim` with the change, with and without `CONFIG_LOG`. The on/off test now checks that a clock above the gate is not changed, that a shared clock is left alone, and that `on()` and `off()` work in an interrupt handler and with a spinlock held.

## 4. Code size

The tables have one row for each tree:

- **RFC head**: the RFC as published.
- **RFC head with fixes**: the RFC with the walk corrected (the three defects of section 2.1).
- **output gate**: this proposal.

### 4.1 `hello_world` on the reference board of the RFC

The benchmark of the RFC is `samples/hello_world` on `lpcxpresso55s69//cpu0`, built once with `clock_control` and once with clock management and `CONFIG_CLOCK_CONTROL=n`. The values are the `FLASH` figure of the linker, with the difference to the RFC head in parentheses. Each mode has a second column with `CONFIG_LOG=y`. The `clock_control` build has no modes, so its row has two values.

**`hello_world` as it is.** It calls neither `on()` nor `off()`.

| Build | static | static, `LOG=y` | `RUNTIME` | `RUNTIME`, `LOG=y` | `SET_RATE` | `SET_RATE`, `LOG=y` |
|---|---:|---:|---:|---:|---:|---:|
| `clock_control`, clock management off | 21108 | 32812 | - | - | - | - |
| RFC head | 21772 | 34388 | 24376 | 37116 | 27660 | 40504 |
| RFC head with fixes | 21772 (+0) | 34388 (+0) | 24668 (+292) | 37412 (+296) | 28044 (+384) | 40888 (+384) |
| output gate | 21784 (+12) | 34380 (-8) | 24452 (+76) | 37188 (+72) | 27736 (+76) | 40568 (+64) |

The growth of the proposal is the gate pointer of each linked output, and with `RUNTIME` the new form of `clock_management_disable_unused()`. RAM does not change. Against the `clock_control` build, clock management in static mode costs 664 bytes at the RFC head and 676 bytes with the proposal.

**`hello_world` with one consumer that calls `on()` and `off()`.** On this board the clock above the output of the consumer has no `on_off` function, so the calls do nothing in the proposal.

| Build | static | static, `LOG=y` | `RUNTIME` | `RUNTIME`, `LOG=y` | `SET_RATE` | `SET_RATE`, `LOG=y` |
|---|---:|---:|---:|---:|---:|---:|
| RFC head | 22096 | 34712 | 24804 | 37556 | 28088 | 40928 |
| RFC head with fixes | 22104 (+8) | 34720 (+8) | 24984 (+180) | 37740 (+184) | 28360 (+272) | 41200 (+272) |
| output gate | 21996 (-100) | 34596 (-116) | 24776 (-28) | 37512 (-44) | 28060 (-28) | 40892 (-36) |

### 4.2 Three applications on xG24

Board `xg24_rb4186c`. The first row is the port built with `clock_control`. The other rows have `CONFIG_CLOCK_MANAGEMENT=y` and `CONFIG_CLOCK_CONTROL=n`. The port needs a working `on()` to run, so the table has no row for the unchanged RFC head. Each cell is flash bytes, with the difference to the `clock_control` build in parentheses.

**Static mode**

| Build | `hello_world` | `adc_api` | `peripheral_hr` |
|---|---:|---:|---:|
| `clock_control` | 26816 | 100016 | 259768 |
| RFC head with fixes, drivers call `on()` and `off()` | 28186 (+1370) | 100878 (+862) | 261239 (+1471) |
| output gate, drivers call `on()` and `off()` | 28074 (+1258) | 100758 (+742) | 261115 (+1347) |
| output gate, drivers request states | 28114 (+1298) | 100898 (+882) | 261155 (+1387) |

**With `CONFIG_CLOCK_MANAGEMENT_RUNTIME`**

| Build | `hello_world` | `adc_api` | `peripheral_hr` |
|---|---:|---:|---:|
| `clock_control` | 26816 | 100016 | 259768 |
| RFC head with fixes, drivers call `on()` and `off()` | 30150 (+3334) | 103002 (+2986) | 263303 (+3535) |
| output gate, drivers call `on()` and `off()` | 29874 (+3058) | 102714 (+2698) | 263015 (+3247) |
| output gate, drivers request states | 29898 (+3082) | 102886 (+2870) | 263039 (+3271) |

The table above shows two variants, one that uses `on()` and `off()` in drivers, and one that uses state requests. The state request one is slightly larger than the on/off one, but still mostly smaller than the current RFC.

## 5. Run-time cost

This section gives the cost of each call on two clock chains. The measurement application makes the calls directly, one at a time, so the numbers are independent of the device driver that owns the clock.

- **Chain A** is a real peripheral clock chain of xG24 with three clocks: the multiplexer and gate of a peripheral, the group multiplexer and the oscillator. The chain of the ADC is used.
- **Chain B** is a chain of test clocks without hardware: two gates below a fixed source.

The platform is xG24 (Cortex-M33) with the builds of section 4.2. Each cell is "instructions from call to return / of which with interrupts locked / CPU cycles on an `xg24_rb4186c` board". The instruction counts come from an instruction trace in an instruction-accurate emulator of the xG24. They include a wrapper function of a few instructions around each call, which is the same in every row. The cycle count is from `DWT_CYCCNT`, read around the same wrapper call.

With `RUNTIME` the cost depends on whether the caller is the first user. The tables have a column for each case.

**Chain A (peripheral clock of xG24)**

| Build | `on()`, first user | `on()`, second user | `off()`, one user left | `off()`, last user |
|---|---:|---:|---:|---:|
| `clock_control_on()` and `off()` | 51 / 0 / 116 | 30 / 0 / 82 | 33 / 0 / 80 | 33 / 0 / 81 |
| RFC head with fixes, static | 219 / 203 / 477 | 219 / 203 / 477 | 221 / 205 / 485 | 221 / 205 / 485 |
| output gate, static | 62 / 38 / 159 | 62 / 38 / 159 | 64 / 40 / 165 | 64 / 40 / 165 |
| RFC head with fixes, `RUNTIME` | 256 / 239 / 548 | 182 / 165 / 404 | 184 / 167 / 408 | 250 / 233 / 546 |
| output gate, `RUNTIME` | 72 / 47 / 180 | 33 / 8 / 100 | 37 / 12 / 104 | 77 / 52 / 189 |

**Chain B (test clocks)**

| Build | `on()`, first user | `on()`, second user | `off()`, one user left | `off()`, last user |
|---|---:|---:|---:|---:|
| RFC head with fixes, static | 113 / 97 / 252 | 113 / 97 / 252 | 113 / 97 / 252 | 113 / 97 / 252 |
| output gate, static | 36 / 12 / 103 | 36 / 12 / 103 | 36 / 12 / 103 | 36 / 12 / 103 |
| RFC head with fixes, `RUNTIME` | 164 / 147 / 336 | 103 / 86 / 222 | 106 / 89 / 231 | 152 / 135 / 321 |
| output gate, `RUNTIME` | 46 / 21 / 124 | 33 / 8 / 94 | 37 / 12 / 98 | 49 / 24 / 126 |

The first `on()` of the proposal takes 62 instructions on chain A in static mode and 72 with `RUNTIME`. The RFC head with fixes takes 219 and 256, because it visits three clocks with the lock held. `clock_control_on()` of the Silicon Labs driver takes 51 instructions and no lock: it writes one bit through the set and clear aliases of the register.

On chain B the proposal changes only the gate next to the output. The gate above it has a clock below it, so it is a producer and belongs to a state.

**State requests.** The table gives the cost of the general form, where the power management action calls `clock_management_request_state()`. Two xG24 peripherals are measured from the port with states: one with a source selection and a gate, whose `default` state selects the source and turns the gate on, and one with a gate only. The cells have the same three values as above. These builds have `CONFIG_LOG=n`, so the subsystem lock is a spinlock and the call runs with interrupts locked.

| Peripheral | Mode | `request_state(default)` | `request_state(sleep)` |
|---|---|---:|---:|
| source selection and gate | static | 177 / 154 / 403 | 143 / 111 / 313 |
| source selection and gate | `RUNTIME` | 2168 / 2143 / 4041 | 1266 / 1230 / 2399 |
| gate only | static | 114 / 91 / 263 | 136 / 104 / 301 |
| gate only | `RUNTIME` | 1175 / 1150 / 2211 | 1196 / 1160 / 2255 |

In static mode a state request takes 114 instructions for a gate and 177 with a source selection, where the walk of the RFC takes 219 for `on()`. With `RUNTIME` the same requests take 1175 and 2168 instructions, of which 2143 run with interrupts locked in the second case.

This illustrates that the state request lock should likely always be a mutex, at least with `RUNTIME` enabled.

## 6. ADC driver test with ISR-safe runtime PM

The test runs on an `xg24_rb4186c` radio board. It enables device runtime PM for the ADC, whose driver is `PM_DEVICE_ISR_SAFE`. It checks that the clock enable bit of the ADC is clear before each read and clear again after it, for a single read, a read with four samplings and an asynchronous read. The clock is therefore turned on in a thread with the device spinlock held, and turned off in the interrupt handler that completes the read. The builds have assertions and spinlock validation enabled.

| Run | Clock management core | Clock API of the drivers | `CONFIG_LOG` | Result |
|---:|---|---|---|---|
| 1 | RFC head with fixes | `clock_control` | y | passed: 3 of 3 cases pass |
| 2 | RFC head with fixes | `clock_control` | n | passed: 3 of 3 cases pass |
| 3 | RFC head with fixes | clock management | y | failed: 0 of 3 cases pass (fault detected while running test) |
| 4 | RFC head with fixes | clock management | n | passed: 3 of 3 cases pass |
| 5 | output gate | clock management | y | passed: 3 of 3 cases pass |
| 6 | output gate | clock management | n | passed: 3 of 3 cases pass |

Runs 1 and 2 show that the pattern works with the `clock_control` API of today. Run 3 stops at the assertion `mutexes cannot be used inside ISRs` in `k_mutex_lock()`, at the `clock_management_off()` call in the ADC interrupt handler, and run 4 shows that the same tree passes when logging is off. Runs 5 and 6 pass with the proposal in both configurations.

A selection of the existing driver tests for this board (ADC, UART, counter, watchdog) gives the same results with the proposal and `CONFIG_CLOCK_CONTROL=n` as with `clock_control`, in both forms of the port.

## 7. Limitations and open points

### 7.1 The general case: a driver that requests states

For such a driver the proposal changes nothing, so it has the properties of the state code of the RFC.

**A state request is expensive with `RUNTIME`.** A driver that suspends and resumes often pays this at each transition, and in a build without `CONFIG_LOG` it pays it with interrupts locked, unless the lock is changed back to a mutex.

**In static mode a request applies its states with no vote.** Without `RUNTIME`, a `sleep` request turns off what its states name, also when another consumer needs it. A state that is requested by one device, like the gate states of the xG24 port, does not have this problem.

**`clock_management_disable_unused()` does not know the states.** It turns off the gate of each output that no consumer turned on with `on()`. A gate that a state turned on has no count, so the call turns it off. The RFC has the same conflict for every clock in the tree; the proposal limits it to the gates of outputs and does not remove it. A build whose drivers request states must not call this function, or the function needs a record of the gates that a state holds.

### 7.2 The exception: a driver that calls `on()` and `off()`

**The driver holds its `default` state while its device is suspended.** It requests the state in its init function and gives it up in its deinit function, because its action cannot call `request_state()`. The clocks above its gate therefore stay configured and on between two uses. On xG24 this costs nothing, because the oscillators start on demand from the hardware clock request of the peripheral. On a platform where a state keeps a PLL on, that PLL stays on.

**Only the clock directly above the output is a gate.** If a divider sits between a gate and the output, or if another clock takes the gate as its input, `on()` and `off()` do nothing for that output, and the driver cannot gate its clock in an interrupt handler. The rule can be extended to the first clock with an `on_off` function on a chain of clocks that have one dependent each. The prototype does not do this, because without `RUNTIME` a clock does not know its dependents at run time.

**One gate needs one owner.** A gate driver that serves both kinds of device implements `configure` and `on_off`. For one gate, either the states of its device or the `on()` and `off()` calls of its driver must control it. The count of `on()` does not see a state, and a state does not see the count.

**A register that `on_off` and `configure` share.** `on_off` runs under the gate spinlock, and `configure` runs under the subsystem lock, which is a mutex with `CONFIG_LOG=y`. A clock driver whose `configure` function changes a register that an `on_off` function also changes must protect that change against interrupts itself.

**One output with two consumers in static mode.** Without `RUNTIME` there is no count, so the first `off()` turns the gate off for both.

**The rate in an interrupt handler.** `clock_management_get_rate()` takes the subsystem lock. A driver that needs its rate in an interrupt handler must keep a cached copy and update it from the rate change notification.

### 7.3 Clock drivers and size

**`on_off` functions of producers are no longer called.** In the RFC branch only the two LPC55 PLL drivers implement `on_off`, and their `configure` functions already power the PLL. A PLL that should stop when no consumer needs it must be turned off by a state.

**Each output is one pointer larger.** The gate pointer costs 4 bytes of flash for each output in the image.
