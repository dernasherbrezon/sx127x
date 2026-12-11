package com.leosatdata.sx127x;

import java.util.Collections;
import java.util.List;

import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

/**
 * Manual check of SX1276/77/78 errata 2.3 "Receiver Spurious Reception of a LoRa Signal".
 *
 * RX is tuned to "freq", while TX sends on "freq" and "freq" +/- spur offset. With errata applied RX should get less packets on the spur offsets and the same amount on "freq".
 *
 * System properties: rx, tx - serial ports. freq - frequency in hz. power - TX power in dBm. bw - bandwidth in hz or "all" (default) for every bandwidth below 500kHz. spur - "all" to test spurious reception for wider bandwidths too. sweep - if true, then TX stays on "freq" and RX with errata applied is tried with different frequency shifts.
 */
public class ErrataExperiment {

	private static final Logger LOG = LoggerFactory.getLogger(ErrataExperiment.class);

	// errata applies to all bandwidths below 500kHz
	private static final long[] ALL_BANDWIDTHS = new long[] { 7800, 10400, 15600, 20800, 31250, 41700, 62500, 125000, 250000 };
	// spurious response of wider bandwidths is only above -15dBm. It can't be reached with the boards on the same desk
	private static final long MAX_SPUR_BANDWIDTH = "all".equals(System.getProperty("spur")) ? Long.MAX_VALUE : 41700;
	private static final int SPREADING_FACTOR = 7;
	// less packets in the sweep mode, because it tries many frequencies
	private static final int PACKETS = Boolean.getBoolean("sweep") ? 5 : 20;

	private static final OpMode SLEEP = new OpMode(sx127x_mode_t.SX127X_MODE_SLEEP, sx127x_modulation_t.SX127X_MODULATION_LORA);
	private static final OpMode STANDBY = new OpMode(sx127x_mode_t.SX127X_MODE_STANDBY, sx127x_modulation_t.SX127X_MODULATION_LORA);
	private static final OpMode RX_CONT = new OpMode(sx127x_mode_t.SX127X_MODE_RX_CONT, sx127x_modulation_t.SX127X_MODULATION_LORA);

	public static void main(String[] args) throws InterruptedException {
		String[] devices = LoraTest.findDevices();
		long frequency = Long.parseLong(System.getProperty("freq", "434200000"));
		int power = Integer.parseInt(System.getProperty("power", "2"));

		Sx127x rx = new Sx127x(devices[0], 10000, "rx");
		Sx127x tx = new Sx127x(devices[1], 10000, "tx");
		try {
			rx.start();
			tx.start();
			LOG.info("frequency: {} sf: {} tx power: {} packets: {}", frequency, SPREADING_FACTOR, power, PACKETS);
			for (long bandwidth : bandwidths()) {
				if (Boolean.getBoolean("sweep")) {
					// from -1/4 to 5/4 of the bandwidth with 1/8 of the bandwidth step
					for (int i = -2; i <= 10; i++) {
						long shift = i * bandwidth / 8;
						LOG.info("rx frequency shift: {}", shift);
						run(rx, tx, frequency, bandwidth, 0, power, true, shift);
					}
					continue;
				}
				// see Table 2 in the errata
				long spurOffset = 8 * bandwidth;
				long[] offsets = bandwidth <= MAX_SPUR_BANDWIDTH ? new long[] { 0, spurOffset, -spurOffset } : new long[] { 0 };
				for (long offset : offsets) {
					for (boolean errata : new boolean[] { false, true }) {
						run(rx, tx, frequency, bandwidth, offset, power, errata, null);
					}
				}
			}
		} finally {
			rx.stop();
			tx.stop();
		}
	}

	private static long[] bandwidths() {
		String value = System.getProperty("bw", "all");
		if (value.equals("all")) {
			return ALL_BANDWIDTHS;
		}
		return new long[] { Long.parseLong(value) };
	}

	private static void run(Sx127x rx, Sx127x tx, long frequency, long bandwidth, long offset, int power, boolean errata, Long rxShift) throws InterruptedException {
		prepare(rx, frequency, bandwidth);
		prepare(tx, frequency + offset, bandwidth);
		tx.sx127x_tx_set_pa_config(new PaConfig(sx127x_pa_pin_t.SX127X_PA_PIN_BOOST, power));
		tx.sx127x_lora_tx_set_explicit_header(new sx127x_tx_header_t(true, sx127x_cr_t.SX127X_CR_4_5));
		startRx(rx, errata);
		if (rxShift != null) {
			overrideRxFrequency(rx, frequency + rxShift);
		}
//		logRxRegisters(rx);
		// drop anything received before
		pull(rx);

		int received = 0;
		long totalRssi = 0;
		float totalSnr = 0;
		long totalFrequencyError = 0;
		for (int i = 0; i < PACKETS; i++) {
			String message = LoraTest.createRandom(8);
			tx.sx127x_lora_tx_set_for_transmission(message);
			tx.tx(sx127x_modulation_t.SX127X_MODULATION_LORA);
			// packet is ~100ms on air
			Thread.sleep(500);
			List<sx127x_frame_t> frames = pull(rx);
			for (sx127x_frame_t frame : frames) {
				// ignore packets from other transmitters
				if (!frame.getMessage().equals(message)) {
					continue;
				}
				received++;
				totalRssi += frame.getRssi();
				totalSnr += frame.getSnr();
				totalFrequencyError += frame.getFrequency_error();
			}
		}

		String signal = "";
		if (received > 0) {
			signal = String.format(" avg rssi: %d avg snr: %.1f avg frequency error: %d", totalRssi / received, totalSnr / received, totalFrequencyError / received);
		}
		LOG.info("bandwidth: {} tx offset: {} errata: {} received: {}/{}{}", bandwidth, offset, errata ? "on " : "off", received, PACKETS, signal);
	}

	// replace the frequency set by the driver, keeping the rest of errata registers
	private static void overrideRxFrequency(Sx127x rx, long frequency) {
		int opmod = rx.sx127x_read_register(0x01) & 0b11111000;
		// standby
		rx.sx127x_write_register(0x01, opmod | 0b001);
		long frf = (frequency << 19) / 32_000_000L;
		rx.sx127x_write_register(0x06, (int) (frf >> 16) & 0xFF);
		rx.sx127x_write_register(0x07, (int) (frf >> 8) & 0xFF);
		rx.sx127x_write_register(0x08, (int) frf & 0xFF);
		// rx continuous
		rx.sx127x_write_register(0x01, opmod | 0b101);
	}

	// a single timeout shouldn't abort the whole experiment. The packet is counted as lost, so check the log for errors
	private static List<sx127x_frame_t> pull(Sx127x rx) {
		try {
			return rx.pull();
		} catch (RuntimeException e) {
			LOG.error("unable to pull frames: {}", e.getMessage());
			rx.resetUart();
			return Collections.emptyList();
		}
	}

	// what is actually configured in the chip
//	private static void logRxRegisters(Sx127x rx) {
//		int frf = (rx.sx127x_read_register(0x06) << 16) | (rx.sx127x_read_register(0x07) << 8) | rx.sx127x_read_register(0x08);
//		LOG.info(String.format("rx registers: frf: %d hz 0x2F: 0x%02X 0x30: 0x%02X 0x31: 0x%02X", (frf * 32_000_000L) >> 19, rx.sx127x_read_register(0x2F), rx.sx127x_read_register(0x30), rx.sx127x_read_register(0x31)));
//	}

	private static void prepare(Sx127x device, long frequency, long bandwidth) {
		device.reset();
		device.resetUart();
		device.sx127x_set_opmod(SLEEP);
		device.sx127x_set_frequency(frequency);
		device.sx127x_set_opmod(STANDBY);
		device.sx127x_lora_set_bandwidth(bandwidth);
		device.sx127x_lora_set_spreading_factor(SPREADING_FACTOR);
	}

	private static void startRx(Sx127x rx, boolean errata) {
		// the driver applies errata and sets DIO mapping
		rx.sx127x_set_opmod(RX_CONT);
		if (errata) {
			return;
		}
		// the driver reverts errata
		rx.sx127x_set_opmod(STANDBY);
		// switch RegOpMode to RXCONTINUOUS bypassing the driver, so that errata are not applied again
		rx.sx127x_write_register(0x01, (rx.sx127x_read_register(0x01) & 0b11111000) | 0b101);
	}

}
