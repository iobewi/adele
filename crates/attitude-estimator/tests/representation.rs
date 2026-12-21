use attitude_estimator::{
    AccelerationAid, AccelerationHint, AccelerationSource, AngularVelocity, HintError,
    InertialSample, LeverArm, Measurement, Mounting, RepresentationError, SampleTime, SignedAxis,
    SpecificForce, MAX_ANGULAR_RATE_MDEG_S, MAX_HINT_ACCELERATION_UG, MAX_LEVER_ARM_UM,
    MAX_SPECIFIC_FORCE_UG,
};

const ALL_AXES: [(SignedAxis, [i32; 3]); 6] = [
    (SignedAxis::PosX, [1, 0, 0]),
    (SignedAxis::NegX, [-1, 0, 0]),
    (SignedAxis::PosY, [0, 1, 0]),
    (SignedAxis::NegY, [0, -1, 0]),
    (SignedAxis::PosZ, [0, 0, 1]),
    (SignedAxis::NegZ, [0, 0, -1]),
];

fn cross(a: [i32; 3], b: [i32; 3]) -> [i32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn dot(a: [i32; 3], b: [i32; 3]) -> i32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[test]
fn all_216_axis_triples_against_independent_determinant_oracle() {
    let (mut proper, mut reflected, mut duplicate) = (0, 0, 0);
    for (a, row_a) in ALL_AXES {
        for (b, row_b) in ALL_AXES {
            for (c, row_c) in ALL_AXES {
                let determinant = dot(cross(row_a, row_b), row_c);
                let result = Mounting::new([a, b, c]);
                match determinant {
                    1 => {
                        proper += 1;
                        let mounting = result.unwrap();
                        assert_eq!(mounting.axes(), [a, b, c]);
                        for sensor in [
                            [1, 0, 0],
                            [0, 1, 0],
                            [0, 0, 1],
                            [31, -73, 127],
                            [-20_000_000, 20_000_000, 0],
                            [i32::MAX, -i32::MAX, 1],
                        ] {
                            let expected =
                                [dot(row_a, sensor), dot(row_b, sensor), dot(row_c, sensor)];
                            let body = mounting.sensor_to_body(sensor).unwrap();
                            assert_eq!(body, expected);
                            let transpose = [
                                [row_a[0], row_b[0], row_c[0]],
                                [row_a[1], row_b[1], row_c[1]],
                                [row_a[2], row_b[2], row_c[2]],
                            ];
                            assert_eq!(transpose.map(|row| dot(row, body)), sensor);
                        }
                    }
                    -1 => {
                        reflected += 1;
                        assert_eq!(result, Err(RepresentationError::ReflectedFrame));
                    }
                    0 => {
                        duplicate += 1;
                        assert_eq!(result, Err(RepresentationError::DuplicateAxis));
                    }
                    _ => panic!("signed unit axes have determinant -1, 0 or 1"),
                }
            }
        }
    }
    assert_eq!((proper, reflected, duplicate), (24, 24, 168));
}

#[test]
fn all_signed_indices() {
    for index in i8::MIN..=i8::MAX {
        let expected = match index {
            1 => Ok(SignedAxis::PosX),
            -1 => Ok(SignedAxis::NegX),
            2 => Ok(SignedAxis::PosY),
            -2 => Ok(SignedAxis::NegY),
            3 => Ok(SignedAxis::PosZ),
            -3 => Ok(SignedAxis::NegZ),
            _ => Err(RepresentationError::InvalidAxis),
        };
        assert_eq!(SignedAxis::from_signed_index(index), expected);
    }
}

#[test]
fn mounting_handles_signed_extremes_without_overflow() {
    let flip = Mounting::new([SignedAxis::NegX, SignedAxis::NegY, SignedAxis::PosZ]).unwrap();
    assert_eq!(
        flip.sensor_to_body([i32::MIN, 0, 0]),
        Err(RepresentationError::ArithmeticOverflow)
    );
    assert_eq!(
        flip.sensor_to_body([0, i32::MIN, 0]),
        Err(RepresentationError::ArithmeticOverflow)
    );
    assert_eq!(
        flip.sensor_to_body([i32::MAX, -i32::MAX, i32::MIN]),
        Ok([-i32::MAX, i32::MAX, i32::MIN])
    );
    assert_eq!(
        Mounting::IDENTITY.sensor_to_body([i32::MIN, i32::MAX, 0]),
        Ok([i32::MIN, i32::MAX, 0])
    );
}

#[test]
fn source_specific_force_boundaries() {
    for axis in 0..3 {
        for value in [-MAX_SPECIFIC_FORCE_UG, -1, 0, 1, MAX_SPECIFIC_FORCE_UG] {
            let mut input = [0; 3];
            input[axis] = value;
            assert_eq!(SpecificForce::from_ug(input).unwrap().ug(), input);
        }
        for value in [
            i32::MIN,
            -MAX_SPECIFIC_FORCE_UG - 1,
            MAX_SPECIFIC_FORCE_UG + 1,
            i32::MAX,
        ] {
            let mut input = [0; 3];
            input[axis] = value;
            assert_eq!(
                SpecificForce::from_ug(input),
                Err(RepresentationError::ComponentOutOfRange)
            );
        }
    }
    // Domain validation is not a gravity-norm or saturation decision.
    assert!(SpecificForce::from_ug([0; 3]).is_ok());
    assert!(SpecificForce::from_ug([16_000_000; 3]).is_ok());
}

#[test]
fn source_angular_rate_boundaries() {
    for axis in 0..3 {
        for value in [-MAX_ANGULAR_RATE_MDEG_S, 0, MAX_ANGULAR_RATE_MDEG_S] {
            let mut input = [0; 3];
            input[axis] = value;
            assert_eq!(AngularVelocity::from_mdeg_s(input).unwrap().mdeg_s(), input);
        }
        for value in [
            i32::MIN,
            -MAX_ANGULAR_RATE_MDEG_S - 1,
            MAX_ANGULAR_RATE_MDEG_S + 1,
            i32::MAX,
        ] {
            let mut input = [0; 3];
            input[axis] = value;
            assert_eq!(
                AngularVelocity::from_mdeg_s(input),
                Err(RepresentationError::ComponentOutOfRange)
            );
        }
    }
    // Source range is per axis; calibration will enforce corrected norm.
    assert!(AngularVelocity::from_mdeg_s([2_000_000; 3]).is_ok());
}

#[test]
fn timestamps_preserve_actual_intervals_without_wrap() {
    let zero = SampleTime::from_us(0);
    let last = SampleTime::from_us(u64::MAX);
    assert_eq!(last.us(), u64::MAX);
    assert_eq!(last.elapsed_since(zero), Some(u64::MAX));
    assert_eq!(zero.elapsed_since(last), None);
    assert_eq!(last.elapsed_since(last), Some(0));
    assert_eq!(
        SampleTime::from_us(4809).elapsed_since(SampleTime::from_us(2404)),
        Some(2405)
    );
}

fn sample(time: SampleTime, acceleration_aid: AccelerationAid) -> InertialSample {
    InertialSample {
        sample_time: time,
        specific_force: Measurement::Saturated,
        angular_velocity: Measurement::Available(AngularVelocity::from_mdeg_s([3, -4, 5]).unwrap()),
        acceleration_aid,
    }
}

#[test]
fn independent_sensor_statuses_are_preserved() {
    let mut observation = sample(SampleTime::from_us(42), AccelerationAid::Absent);
    assert_eq!(observation.specific_force, Measurement::Saturated);
    assert_eq!(
        observation.angular_velocity,
        Measurement::Available(AngularVelocity::from_mdeg_s([3, -4, 5]).unwrap())
    );
    observation.specific_force = Measurement::Available(SpecificForce::from_ug([0; 3]).unwrap());
    observation.angular_velocity = Measurement::Missing;
    assert_eq!(observation.angular_velocity, Measurement::Missing);
    assert_eq!(
        observation.specific_force,
        Measurement::Available(SpecificForce::from_ug([0; 3]).unwrap())
    );
    observation.angular_velocity = Measurement::Invalid;
    assert_eq!(observation.angular_velocity, Measurement::Invalid);
}

#[test]
fn acceleration_hint_range_and_provenance() {
    let time = SampleTime::from_us(1234);
    for source in [
        AccelerationSource::CommandModel,
        AccelerationSource::IndependentlyObserved,
    ] {
        for axis in 0..3 {
            for value in [-MAX_HINT_ACCELERATION_UG, 0, MAX_HINT_ACCELERATION_UG] {
                let mut input = [0; 3];
                input[axis] = value;
                let hint = AccelerationHint::new(input, time, source, u32::MAX).unwrap();
                assert_eq!(hint.acceleration_ug(), input);
                assert_eq!(hint.sample_time(), time);
                assert_eq!(hint.source(), source);
                // Even a large declared error is representable, not authorized.
                assert_eq!(hint.uncertainty_ug(), u32::MAX);
            }
            for value in [
                i32::MIN,
                -MAX_HINT_ACCELERATION_UG - 1,
                MAX_HINT_ACCELERATION_UG + 1,
                i32::MAX,
            ] {
                let mut input = [0; 3];
                input[axis] = value;
                assert_eq!(
                    AccelerationHint::new(input, time, source, 0),
                    Err(RepresentationError::ComponentOutOfRange)
                );
            }
        }
    }
}

#[test]
fn hints_are_only_structurally_coherent_at_exact_timestamp() {
    let time = SampleTime::from_us(100);
    let hint = AccelerationHint::new(
        [11, -22, 33],
        time,
        AccelerationSource::CommandModel,
        20_000,
    )
    .unwrap();
    assert_eq!(
        sample(time, AccelerationAid::Absent).coherent_hint(),
        Ok(None)
    );
    assert_eq!(
        sample(
            time,
            AccelerationAid::Invalid(AccelerationSource::CommandModel)
        )
        .coherent_hint(),
        Err(HintError::DeclaredInvalid(AccelerationSource::CommandModel))
    );
    assert_eq!(
        sample(time, AccelerationAid::Available(hint)).coherent_hint(),
        Ok(Some(hint))
    );
    for other_time in [0, 99, 101, u64::MAX] {
        assert_eq!(
            sample(
                SampleTime::from_us(other_time),
                AccelerationAid::Available(hint)
            )
            .coherent_hint(),
            Err(HintError::TimestampMismatch)
        );
    }
    // A mounting affects sensor vectors only; an IMU-point body hint is unchanged.
    let mounting = Mounting::new([SignedAxis::PosY, SignedAxis::NegX, SignedAxis::PosZ]).unwrap();
    assert_eq!(mounting.sensor_to_body([11, -22, 33]), Ok([-22, -11, 33]));
    assert_eq!(hint.acceleration_ug(), [11, -22, 33]);
}

#[test]
fn lever_arm_is_bounded_body_geometry() {
    for axis in 0..3 {
        for value in [-MAX_LEVER_ARM_UM, 0, MAX_LEVER_ARM_UM] {
            let mut input = [0; 3];
            input[axis] = value;
            assert_eq!(LeverArm::from_um(input).unwrap().um(), input);
        }
        for value in [
            i32::MIN,
            -MAX_LEVER_ARM_UM - 1,
            MAX_LEVER_ARM_UM + 1,
            i32::MAX,
        ] {
            let mut input = [0; 3];
            input[axis] = value;
            assert_eq!(
                LeverArm::from_um(input),
                Err(RepresentationError::ComponentOutOfRange)
            );
        }
    }
}
