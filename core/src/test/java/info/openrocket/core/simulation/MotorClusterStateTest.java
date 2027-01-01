package info.openrocket.core.simulation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import org.junit.jupiter.api.Test;

import info.openrocket.core.motor.MotorConfiguration;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.rocketcomponent.AxialStage;
import info.openrocket.core.rocketcomponent.BodyTube;
import info.openrocket.core.rocketcomponent.FlightConfiguration;
import info.openrocket.core.rocketcomponent.Rocket;
import info.openrocket.core.util.BaseTestCase;
import info.openrocket.core.util.Coordinate;
import info.openrocket.core.util.CoordinateIF;

public class MotorClusterStateTest extends BaseTestCase {

	@Test
	public void testGetPropellantMassAtTime() {
		Rocket rocket = new Rocket();
		AxialStage axialStage = new AxialStage();
		rocket.addChild(axialStage);

		FlightConfiguration flightConfiguration = new FlightConfiguration(rocket);
		BodyTube bodyTube = new BodyTube();
		axialStage.addChild(bodyTube);
		bodyTube.setMotorMount(true);

		MotorConfiguration motorConfiguration = new MotorConfiguration(bodyTube, flightConfiguration.getId());
		ThrustCurveMotor motor = new ThrustCurveMotor.Builder()
			.setDiameter(0.05)
			.setLength(0.1)
			.setTimePoints(new double[] { 0, 1, 2 })
			.setThrustPoints(new double[] { 0, 10, 0 })
			.setCGPoints(new CoordinateIF[] {
				new Coordinate(0.05, 0, 0, 0.300),
				new Coordinate(0.05, 0, 0, 0.250),
				new Coordinate(0.05, 0, 0, 0.200) })
			.build();

		motorConfiguration.setMotor(motor);
		flightConfiguration.addMotor(motorConfiguration);

		MotorClusterState state = new MotorClusterState(motorConfiguration);
		assertEquals(0.100, state.getPropellantMass(0.0), 1e-6);
		assertEquals(0.050, state.getPropellantMass(1.0), 1e-6);
		assertEquals(0.0, state.getPropellantMass(2.0), 1e-6);
	}
}
