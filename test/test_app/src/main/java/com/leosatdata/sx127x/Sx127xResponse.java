package com.leosatdata.sx127x;

import java.util.Collections;
import java.util.List;

public class Sx127xResponse {

	public static final int OK = 0;
	// client side failure: serial port error, interrupted or malformed response
	public static final int ERR_COMMUNICATION = 1;
	// same value as SX127X_ERR_TIMEOUT in the firmware
	public static final int ERR_TIMEOUT = 0x107;

	private int statusCode;
	private String failureMessage;
	private List<String> response;

	static Sx127xResponse success(List<String> response) {
		Sx127xResponse result = new Sx127xResponse();
		result.setStatusCode(OK);
		result.setResponse(response);
		return result;
	}

	static Sx127xResponse failure(int statusCode, String failureMessage) {
		Sx127xResponse result = new Sx127xResponse();
		result.setStatusCode(statusCode);
		result.setFailureMessage(failureMessage);
		result.setResponse(Collections.emptyList());
		return result;
	}

	static Sx127xResponse parseError(String errorLine) {
		int comma = errorLine.indexOf(',');
		if (comma == -1) {
			return failure(ERR_COMMUNICATION, errorLine);
		}
		try {
			return failure(Integer.parseInt(errorLine.substring(0, comma)), errorLine.substring(comma + 1));
		} catch (NumberFormatException e) {
			return failure(ERR_COMMUNICATION, errorLine);
		}
	}

	public int getStatusCode() {
		return statusCode;
	}

	public void setStatusCode(int statusCode) {
		this.statusCode = statusCode;
	}

	public String getFailureMessage() {
		return failureMessage;
	}

	public void setFailureMessage(String failureMessage) {
		this.failureMessage = failureMessage;
	}

	public List<String> getResponse() {
		return response;
	}

	public void setResponse(List<String> response) {
		this.response = response;
	}

}
