# ROS 2 security and console authority

Runtime 0.3.0 adds optional security declarations to the 0.0.1 document
grammar. An omitted security block inherits the ROS environment. The
[complete supervised example](../examples/ros2/secure.hard) separates the
session that can call a trajectory action from the process that can authorize it.

```hard
authority {
    provider console
    enclave /bench/authority
    require occupancy
    require onsite
    timeout 150ms
    on lost cancel
}
transport ros2 {
    security {
        mode enforce
        keystore /etc/hard/keys
        enclave /bench/session
    }
    # The reviewed source, supervisor, fault topic, action and motor monitor follow.
}
```

## Security modes

| Mode | Required fields | ROS child process |
| --- | --- | --- |
| disabled | mode only | Disables ROS security unless inherited security is enabled, in which case startup is refused |
| permissive | keystore, enclave | Enables ROS security with Permissive fallback unless the parent requires enforcement |
| enforce | keystore, enclave | Requires readable credentials and Enforce mode |

Use absolute paths. The launcher sets ROS_SECURITY_ENABLE, ROS_SECURITY_STRATEGY,
ROS_SECURITY_KEYSTORE and ROS_SECURITY_ENCLAVE_OVERRIDE for secured children.
Offline checks and policy export do not load the key material. The middleware
authenticates certificates and enforces signed governance and permissions.
Use enforce for physical deployments. Do not put credentials in source control.

## Review before signing

```sh
hard check examples/ros2/secure.hard
hard policy examples/ros2/secure.hard > policy.xml
```

The XML targets SROS2 policy 0.2.0. It covers the supervised session and the
issuer only. The session subscribes to feedback, faults and grants and calls
the declared action. The issuer publishes grants. Both use ROS infrastructure
topics. Add separate reviewed policies for the controller and sensors. Inspect
the resulting DDS permissions for the intended domain, default denial and
exclusive publication rights on the supervisor topic. The runtime cannot attest
that every other participant has a correctly scoped certificate.

For an isolated test, use a fresh temporary keystore with ROS 2 Jazzy and
the intended ROS_DOMAIN_ID set before generating artifacts.

```sh
ros2 security create_keystore "$TEST_DIR/keys"
ros2 security generate_artifacts -k "$TEST_DIR/keys" -p policy.xml
```

In production keep the signing keys offline. Deploy only the matching enclave
and public trust material at each endpoint. Use distinct process identities
or isolated mounts. A shared path in the definition can resolve to distinct
mounts on separate hosts. Unsecured peers may become unreachable.

## Console issuer

The optional console provider requires an isolated supervised ROS session,
distinct enforced enclaves, matching 150 ms feedback and authorization windows,
and cancellation on loss. No server or control block may share this profile.
The Linux issuer uses the system Python interpreter and rclpy. It pairs with
one existing HARD subscription and pins its endpoint ID.

```text
hard authority FILE --robot ID --address IP --session NAME
```

The console and issuer share a private 0700 directory in HARD_AUTHORITY_DIR.
Trust all processes with that UID. ID is a console host identifier consisting
of the h2 prefix, a colon and sixteen lowercase hex digits. NAME is the full
HARD session node name. The console checks onsite membership, current occupancy,
device state and competing work. It sends local datagrams only during an
explicit hold. The issuer checks the offer nonce, browser binding, occupancy
epoch, sequence and decision time. The first pulse pairs the session. Subsequent
fresh pulses each authorize one renewal. The offer expires after 90 seconds,
the hold lasts at most ten seconds and a gap of 115 ms ends renewal. HARD
expires grants 150 ms after their original decision time. No reset approval
is issued. Synchronize clocks and measure end-to-end latency before deployment.

A lease applies to the whole declared session. Neither a browser nor an
occupancy snapshot is an independent safety interlock. Retain hardware stops
and independent exclusion of conflicting commands.
