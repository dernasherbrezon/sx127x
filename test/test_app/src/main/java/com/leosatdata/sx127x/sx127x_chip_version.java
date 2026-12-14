package com.leosatdata.sx127x;

public enum sx127x_chip_version {
	SX1276_VERSION(0x12), SX1272_VERSION(0x22);

	private final int code;

	private sx127x_chip_version(int code) {
		this.code = code;
	}

	public static sx127x_chip_version valueOfCode(int code) {
		for (sx127x_chip_version cur : values()) {
			if (cur.code == code) {
				return cur;
			}
		}
		return null;
	}
}
