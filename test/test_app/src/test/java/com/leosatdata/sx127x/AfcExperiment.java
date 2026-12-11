package com.leosatdata.sx127x;

import java.util.List;

public class AfcExperiment {

	private static long frequency;
	private static OpMode sleep = new OpMode(sx127x_mode_t.SX127X_MODE_SLEEP, sx127x_modulation_t.SX127X_MODULATION_FSK);

	private enum Run {
		// baseline
		AFC_AUTO_CLEAR(true, true),
		// non-zero AFC column here means auto clear was wiping the register
		AFC_NO_AUTO_CLEAR(true, false),
		// control. if large shifts are lost here, then AFC is what makes them work
		AFC_OFF(false, false);

		private final boolean afcAuto;
		private final boolean autoClear;

		private Run(boolean afcAuto, boolean autoClear) {
			this.afcAuto = afcAuto;
			this.autoClear = autoClear;
		}
	}

	public static void main(String[] args) {
		String[] devices = LoraTest.findDevices();
		Sx127x rx = new Sx127x(devices[0], 10000, "rx");
		Sx127x tx = new Sx127x(devices[1], 10000, "tx");
		rx.start();
		tx.start();

		String freqStr = System.getProperty("freq");
		if (freqStr == null) {
			freqStr = "434200000";
		}
		frequency = Long.valueOf(freqStr);

//		int[] steps = new int[] { 10000, 5000, 1000, 500 };
		int[] steps = new int[] { 10000, 5000 };
		// must be wider than signal half-width (fdev + bitrate / 2) plus the maximum frequency offset
		float[] afc = new float[] { 50000 };

		// test different afc bandwidths for different freq shifts

		for (Run run : Run.values()) {
			for (float curAfc : afc) {
				for (int curStep : steps) {
					prepare(rx);
					prepare(tx);
					// default 3 bytes is too short for preamble detection followed by AFC
					tx.sx127x_set_preamble_length(8);
					// leave some room for the difference between crystals
					rx.sx127x_fsk_ook_rx_set_bandwidth(15000);
					rx.sx127x_fsk_ook_rx_set_afc_bandwidth(curAfc);
					rx.sx127x_fsk_ook_rx_set_afc_auto(run.afcAuto);
					rx.sx127x_fsk_ook_rx_set_trigger(sx127x_rx_trigger_t.SX127X_RX_TRIGGER_PREAMBLE);
					// disabled by default. without it preamble trigger never fires
					rx.sx127x_fsk_ook_rx_set_preamble_detector(new PreambleConfig(true, 2, 0x0A));
					// RegAfcFei: AfcAutoClearOn. do not carry correction over to the next packet
					rx.sx127x_write_register(0x1a, run.autoClear ? 0x01 : 0x00);
					// RegSyncConfig: restart RX with PLL re-lock because AFC changes frequency. 2 bytes syncword
					rx.sx127x_write_register(0x27, 0x91);
					rx.sx127x_set_opmod(new OpMode(sx127x_mode_t.SX127X_MODE_RX_CONT, sx127x_modulation_t.SX127X_MODULATION_FSK));

					int dopplerShift = 10000;
					long max = frequency + dopplerShift;
					long min = frequency - dopplerShift;
					long current = max;
					// 200 bytes - average beacon size
					String message = LoraTest.createRandom(200);
					long diff = dopplerShift;
					System.out.println(run + "," + curStep + "," + curAfc);
					System.out.println("======================");
					// rx is at frequency
					while (current >= min) {
						tx.sx127x_set_opmod(sleep);
						tx.sx127x_set_frequency(current);
						tx.sx127x_fsk_ook_tx_set_for_transmission(message);
						tx.tx(sx127x_modulation_t.SX127X_MODULATION_FSK);

						List<sx127x_frame_t> frames = LoraTest.pullFrames(rx, 1);
						String freqError;
						if (frames.isEmpty()) {
							freqError = "---";
						} else {
							freqError = String.valueOf(frames.get(0).getFrequency_error()) + " " + String.valueOf(calculateFreq(rx));
						}
						System.out.println("\t" + diff + "\t" + freqError);

						diff -= curStep;
						current -= curStep;
					}
				}
			}
		}
	}

	private static void prepare(Sx127x device) {
		device.reset();
		device.resetUart();
		device.sx127x_set_opmod(sleep);
		device.sx127x_set_frequency(frequency);

		device.sx127x_fsk_ook_set_bitrate(9600);
		device.sx127x_fsk_ook_rx_set_bandwidth(12000);
		device.sx127x_fsk_ook_set_packet_format(new PacketFormat(sx127x_packet_format_t.SX127X_VARIABLE, 255));
		device.sx127x_tx_set_pa_config(new PaConfig(sx127x_pa_pin_t.SX127X_PA_PIN_BOOST, 4));
		device.sx127x_fsk_ook_set_syncword("1A12");
	}

	private static float calculateFreq(Sx127x rx) {
		int msb = rx.sx127x_read_register(0x1d);
		int lsb = rx.sx127x_read_register(0x1e);
		int value = (msb << 8) | lsb;
		int bit;
		if ((value & 0x8000) > 0) {
			value = ((~value) + 1) & 0xFFFF;
			bit = -1;
		} else {
			bit = 1;
		}
		float fstep = 32000000.0f / (1 << 19);
		return bit * fstep * value;
	}

}
