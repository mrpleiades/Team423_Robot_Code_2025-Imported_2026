package frc.robot.controllers;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.Nat;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.util.sendable.SendableRegistry;

public class ADRCController implements Sendable, AutoCloseable {
    private double kp;
    private double kd;
    private double b0;
    private Matrix<N3, N3> A;
    private Matrix<N3, N1> B;
    private Matrix<N3, N1> L;
    private Matrix<N3, N1> x_hat;
    private Matrix<N3, N1> x_hat_prev;
    private double u;
    private double u_prev;
    private double y;
    private boolean continuous;
    private double tolerance;
    private Double setpoint;
    private double dt; // Discrete time step
    private double inputMax;
    private double inputMin;
    
    public ADRCController(double kp, double kd, double b0, Matrix<N3, N3> A, Matrix<N3, N1> B, Matrix<N3, N1> L, double dt) {
        this.kp = kp;
        this.kd = kd;
        this.b0 = b0;
        this.A = A;
        this.B = B;
        this.L = L;
        this.x_hat = new Matrix<>(Nat.N3(), Nat.N1());
        this.x_hat_prev = new Matrix<>(Nat.N3(), Nat.N1());
        this.u = 0;
        this.u_prev = 0;
        this.y = 0;
        this.continuous = false;
        this.tolerance = 0.05; // Default tolerance
        this.setpoint = null;
        this.dt = dt;
        SendableRegistry.addLW(this, "ADRCController");
    }

    public void reset() {
        this.x_hat.fill(0.0);
        this.x_hat_prev.fill(0.0);
        this.u = 0;
        this.u_prev = 0;
        this.y = 0;
    }

    public void setInitialState(Matrix<N3, N1> initialState) {
        this.x_hat = initialState.copy();
        this.x_hat_prev = initialState.copy();
    }

    public double calculate(double measurement) {
        this.y = measurement;
        if (setpoint == null) {
            throw new IllegalStateException("Setpoint has not been set.");
        }

        // ESO (Extended State Observer) implementation in discrete time
        Matrix<N3, N1> x_hat = A.times(x_hat_prev)
            .plus(B.times(u_prev))
            .plus(L.times(y));

        // Control law
        double error = getContinuousError(setpoint - x_hat.get(0, 0));
        double sum1 = kp * error;
        double sum2 = sum1 - kd * x_hat.get(1, 0);
        double sum3 = sum2 - x_hat.get(2, 0);
        u = sum3 * b0;
        u_prev = u;

        // Update previous states
        x_hat_prev = x_hat.copy();

        return u;
    }

    public void setGains(double kp, double kd, double b0, Matrix<N3, N3> A, Matrix<N3, N1> B, Matrix<N3, N1> L) {
        this.kp = kp;
        this.kd = kd;
        this.b0 = b0;
        this.A = A;
        this.B = B;
        this.L = L;
    }

    public void enableContinuousInput(double minimumInput, double maximumInput) {
        this.continuous = true;
        this.inputMin = minimumInput;
        this.inputMax = maximumInput;
    }

    public void disableContinuousInput() {
        this.continuous = false;
    }

    private double getContinuousError(double error) {
        if (continuous) {
            error = MathUtil.inputModulus(error, inputMin, inputMax);
        }
        return error;
    }

    public void setTolerance(double tolerance) {
        this.tolerance = tolerance;
    }

    public boolean atSetpoint() {
        if (setpoint == null) {
            return false;
        }
        return Math.abs(getContinuousError(setpoint - y)) < tolerance;
    }

    public void setSetpoint(double setpoint) {
        if (continuous) {
            this.setpoint = MathUtil.inputModulus(setpoint, inputMin, inputMax);
        } else {
            this.setpoint = setpoint;
        }
    }

    public double getSetpoint() {
        return setpoint;
    }

    @Override
    public void close() {
        SendableRegistry.remove(this);
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        builder.setSmartDashboardType("ADRCController");
        builder.addDoubleProperty("kp", () -> kp, (value) -> kp = value);
        builder.addDoubleProperty("kd", () -> kd, (value) -> kd = value);
        builder.addDoubleProperty("b0", () -> b0, (value) -> b0 = value);
        builder.addDoubleArrayProperty("A", () -> A.getData(), (value) -> A = new Matrix<>(Nat.N3(), Nat.N3(), value));
        builder.addDoubleArrayProperty("B", () -> B.getData(), (value) -> B = new Matrix<>(Nat.N3(), Nat.N1(), value));
        builder.addDoubleArrayProperty("L", () -> L.getData(), (value) -> L = new Matrix<>(Nat.N3(), Nat.N1(), value));
        builder.addDoubleArrayProperty("x_hat", () -> x_hat.getData(), null);
        builder.addDoubleArrayProperty("x_hat_prev", () -> x_hat_prev.getData(), null);
        builder.addDoubleProperty("u", () -> u, null);
        builder.addDoubleProperty("tolerance", () -> tolerance, (value) -> tolerance = value);
        builder.addDoubleProperty("setpoint", () -> setpoint != null ? setpoint : 0, (value) -> setSetpoint(value));
        builder.addDoubleProperty("measurement", () -> y, null);
    }

}