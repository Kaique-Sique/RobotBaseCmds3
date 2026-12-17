
package com.team254.lib.drivers;

import com.ctre.phoenix6.StatusCode;
import org.wpilib.driverstation.DriverStationErrors;

import java.util.function.Supplier;

public class Phoenix6Util {

    /**
     * Checks the specified status code for issues.
     *
     * @param statusCode status code
     * @param message message to print if an error occurs
     */
    public static void checkError(StatusCode statusCode, String message) {
        if (statusCode != StatusCode.OK) {
            DriverStationErrors.reportError(message + " " + statusCode, false);
        }
    }

    public static boolean checkErrorAndRetry(
            Supplier<StatusCode> function, int numTries) {

        StatusCode code = function.get();
        int tries = 0;

        while (code != StatusCode.OK && tries < numTries) {
            DriverStationErrors.reportWarning(
                    "Retrying CTRE Device Config " + code.getName(), false);

            code = function.get();
            tries++;
        }

        if (code != StatusCode.OK) {
            DriverStationErrors.reportError(
                    "Failed to execute Phoenix API call after "
                            + (numTries + 1) + " attempts", false);
            return false;
        }

        return true;
    }

    /**
     * Checks the specified status code and throws an exception if an issue occurs.
     *
     * @param statusCode status code
     * @param message message to include in the exception
     */
    public static void checkErrorWithThrow(StatusCode statusCode, String message) {
        if (statusCode != StatusCode.OK) {
            throw new RuntimeException(message + " " + statusCode);
        }
    }

    public static boolean checkErrorAndRetry(Supplier<StatusCode> function) {
        return checkErrorAndRetry(function, 2);
    }
}
