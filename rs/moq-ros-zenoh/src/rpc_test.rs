use super::*;

#[test]
fn one_bridge_serves_a_native_client_until_a_local_server_appears() {
    let mut d = Discovery::default();
    let name = "/add";
    let ty = "example_interfaces/srv/AddTwoInts";
    let endpoint = |kind, bridge, zid: &str| Endpoint {
        name: name.into(),
        ty: ty.into(),
        kind,
        bridge,
        zid: zid.parse().unwrap(),
        qos: Default::default(),
    };
    let client = [1; 16];
    d.endpoints
        .insert(client, endpoint(Kind::Client, false, "1"));
    let a = endpoint(Kind::Service, true, "2");
    let b = endpoint(Kind::Service, true, "3");
    let (first, second) = (a.zid, b.zid);
    d.endpoints.insert([2; 16], a);
    d.endpoints.insert([3; 16], b);
    assert!(d.route(&client, name, ty, first).is_some());
    assert!(d.route(&client, name, ty, second).is_none());
    for control in ["/fib/_action/get_result", "/fib/_action/cancel_goal"] {
        for e in d.endpoints.values_mut() {
            e.name = control.into();
        }
        for (zid, route) in [(first, Route::CheckPeers), (second, Route::OwnedGoalsOnly)] {
            assert_eq!(d.route(&client, control, ty, zid), Some(route));
        }
    }
    for e in d.endpoints.values_mut() {
        e.name = name.into();
    }
    d.endpoints.remove(&[2; 16]);
    assert!(d.route(&client, name, ty, second).is_some());
    d.endpoints
        .insert([4; 16], endpoint(Kind::Client, true, "4"));
    assert!(d.route(&[4; 16], name, ty, second).is_none());
    d.endpoints
        .insert([5; 16], endpoint(Kind::Service, false, "5"));
    assert!(d.route(&client, name, ty, second).is_none());
}
