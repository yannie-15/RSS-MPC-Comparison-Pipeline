"""Small native regression of queried ABI, both tracking models and full-K traces.

This checks real solves and independent original-unit constraints, without making
a timing claim. No solver argument setter is used.
"""
from __future__ import annotations
import argparse
import ctypes as C
import json
import math
import os
from pathlib import Path
import struct
from build_current import Config


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--dll', type=Path, required=True)
    args = ap.parse_args()
    path = args.dll.resolve()
    directory = os.add_dll_directory(str(path.parent)) if hasattr(os, 'add_dll_directory') else None
    lib = C.CDLL(str(path))
    lib.rss_cpp_horizon.restype = C.c_int32
    lib.rss_cpp_abi_info_json.restype = C.c_char_p
    k = lib.rss_cpp_horizon()
    info = json.loads(lib.rss_cpp_abi_info_json())
    assert info['horizon'] == k and k > 0

    class Diagnostic(C.Structure):
        _fields_ = [('status', C.c_int32), ('iterations', C.c_int32),
                    ('quality', C.c_double * 6), ('finite', C.c_int32), ('accepted', C.c_int32)]

    class Result(C.Structure):
        _fields_ = [('u', C.c_double * (k * 3)), ('x', C.c_double * ((k + 1) * 6)),
                    ('diagnostic', Diagnostic * 3), ('all_iterations_solved', C.c_int32),
                    ('calculate_time', C.c_double), ('prepare_time', C.c_double)]

    class ResultV2(C.Structure):
        _fields_ = [('abi_version', C.c_uint32), ('struct_size', C.c_uint32),
                    ('compatibility', Result), ('native_nx', C.c_int32), ('raw_available', C.c_int32),
                    ('raw_nu', C.c_double * ((k + 1) * 3)), ('pose', C.c_double * ((k + 1) * 3))]

    assert info['config_size'] == C.sizeof(Config)
    assert info['result_size'] == C.sizeof(Result)
    assert info['result_v2_size'] == C.sizeof(ResultV2)
    lib.rss_cpp_create_v2.argtypes = [C.POINTER(Config), C.c_int32, C.c_char_p, C.c_char_p, C.c_char_p, C.POINTER(C.c_double)]
    lib.rss_cpp_create_v2.restype = C.c_void_p
    lib.rss_cpp_destroy.argtypes = [C.c_void_p]
    lib.rss_cpp_solve.argtypes = [C.c_void_p, C.POINTER(C.c_double), C.POINTER(C.c_double), C.POINTER(C.c_double), C.POINTER(Result)]
    lib.rss_cpp_solve_velocity_v2.argtypes = [C.c_void_p, C.POINTER(C.c_double), C.POINTER(C.c_double), C.POINTER(C.c_double), C.POINTER(ResultV2)]
    for name in ('rss_cpp_execution_info_json', 'rss_cpp_dimensions_json', 'rss_cpp_hpipm_settings_json'):
        getattr(lib, name).argtypes = [C.c_void_p]
        getattr(lib, name).restype = C.c_char_p
    lib.rss_perf_get_profile_json.restype = C.c_char_p
    wheels = [.3275,.1675,-.3275,.1675,-.3275,-.1675,.3275,-.1675]
    config = Config(.01, (C.c_double * 8)(*wheels), (C.c_double * 9)(30,0,0,0,30,0,0,0,1),
                    (C.c_double * 9)(.3,0,0,0,.3,0,0,0,.3), 5., 15.707963267948966, .01, 123., 999)
    pose = (C.c_double * 3)(0.,0.,0.)
    velocity = (C.c_double * 3)(.5,0.,0.)
    qv = (C.c_double * 9)(1,0,0,0,1,0,0,0,1)
    cases = []
    for mode in ('speed_abs', 'robust'):
        for task in ('position', 'velocity'):
            handle = lib.rss_cpp_create_v2(C.byref(config), 2, mode.encode(), task.encode(), None, qv)
            assert handle
            try:
                dims = json.loads(lib.rss_cpp_dimensions_json(handle))
                nx = 6 if task == 'position' else 3
                assert len(dims['stages']) == k + 1
                assert all(s['nx'] == nx for s in dims['stages'])
                settings = json.loads(lib.rss_cpp_hpipm_settings_json(handle))
                assert settings['mode'] == mode
                reference = (C.c_double * ((k + 1) * 3))()
                for stage in range(k + 1):
                    reference[3 * stage] = .0075 * stage if task == 'position' else .75
                wrong_size_rejected = None
                if task == 'velocity':
                    invalid = ResultV2(abi_version=2, struct_size=C.sizeof(ResultV2)-8, native_nx=-99)
                    assert lib.rss_cpp_solve_velocity_v2(handle, pose, reference, velocity, C.byref(invalid)) == -1
                    assert invalid.native_nx == -99
                    wrong_size_rejected = True
                result = Result()
                # Repeated calls exercise profile reset and reuse without dropping rows.
                for repeat in range(2):
                    if task == 'position':
                        assert lib.rss_cpp_solve(handle, pose, reference, velocity, C.byref(result)) == 0
                    else:
                        v2 = ResultV2(abi_version=2, struct_size=C.sizeof(ResultV2))
                        assert lib.rss_cpp_solve_velocity_v2(handle, pose, reference, velocity, C.byref(v2)) == 0
                        assert v2.native_nx == 3 and v2.raw_available == 1
                        result = v2.compatibility
                    selected = json.loads(lib.rss_cpp_execution_info_json(handle))
                    assert selected['usable'] and selected['checks_passed'] and selected['kind'] in (1, 2)
                    profile = json.loads(lib.rss_perf_get_profile_json())
                    assert len(profile['attempts']) == profile['profile']['solve_calls'] > 0
                    bit_mismatches = mapping_count = 0
                    for attempt in profile['attempts']:
                        assert attempt['horizon'] == k and attempt['wheel_count'] == 4
                        raw = attempt['raw_candidate']
                        assert len(raw['u']) == len(raw['anchor']) == k
                        state = raw['x'] if nx == 6 else raw['nu']
                        assert len(state) == k + 1 and all(len(row) == nx for row in state)
                        transform = attempt['variable_translation']
                        assert len(transform['stages']) == k + 1
                        assert transform['coefficient_hash_before'] == transform['coefficient_hash_after']
                        assert len(attempt['first_step_redundant_linear_steering']['rows']) == 8
                        for stage, transform_stage in enumerate(transform['stages']):
                            raw_z = (raw['u'][stage] if stage < k else []) + state[stage]
                            mapped = [w + shift for w, shift in zip(transform_stage['native_w'], transform_stage['shift'])]
                            assert len(mapped) == len(raw_z) == nx + (3 if stage < k else 0)
                            for a, b in zip(mapped, raw_z):
                                assert math.isfinite(a) and math.isfinite(b) and a == b
                                bit_mismatches += struct.pack('d', a) != struct.pack('d', b)
                                mapping_count += 1
                    # Independent rollout and physical units from the selected u.
                    states = [[0.,0.,0.,.5,0.,0.]]
                    for stage in range(k):
                        old = states[-1]
                        states.append([old[j] + .01 * old[j+3] +
                                       (reference[3*stage+j] - reference[3*(stage+1)+j] if task == 'position' else 0.)
                                       for j in range(3)] + [old[j+3] + result.u[3*stage+j] for j in range(3)])
                    residual = max(abs(value - result.x[6*stage+j])
                                   for stage, row in enumerate(states) for j, value in enumerate(row))
                    assert residual <= 1e-8
                    wheel_violation = cone_violation = first_speed = first_rate = 0.
                    st, ct = math.sin(.01*config.rate), math.cos(.01*config.rate)
                    for stage in range(k):
                        for wheel in range(4):
                            wx, wy = wheels[2*wheel:2*wheel+2]
                            a, b = states[stage], states[stage+1]
                            ax, ay = a[3]-wy*a[5], a[4]+wx*a[5]
                            bx, by = b[3]-wy*b[5], b[4]+wx*b[5]
                            dot, cross = ax*bx+ay*by, ax*by-ay*bx
                            speed = math.hypot(bx,by)
                            wheel_violation = max(wheel_violation,speed-config.vmax)
                            cone_violation = max(cone_violation,ct*abs(cross)-st*dot)
                            if stage == 0:
                                first_speed = max(first_speed,speed)
                                first_rate = max(first_rate,abs(math.atan2(cross,dot))/.01)
                    assert wheel_violation <= 1e-5 and cone_violation <= 1e-6
                    assert first_speed <= config.vmax*(1+1e-6) and first_rate <= config.rate*(1+1e-6)
                    cases.append(dict(mode=mode, task=task, repeat=repeat, horizon=k,
                        native_nx=nx, kind=selected['kind'], status=selected['status'],
                        attempts=len(profile['attempts']), mapped_values=mapping_count,
                        native_calculate_s=result.calculate_time,
                        native_solve_s=sum(a['solve_s'] for a in profile['attempts']),
                        v2_wrong_size_rejected=wrong_size_rejected,
                        signed_zero_bit_mismatches=bit_mismatches, state_residual=residual,
                        wheel_violation_mps=wheel_violation, cone_violation_m2ps2=cone_violation,
                        first_speed_mps=first_speed, first_rate_radps=first_rate))
            finally:
                lib.rss_cpp_destroy(handle)
    print(json.dumps(dict(passed=True, abi_info=info, cases=cases), indent=2))


if __name__ == '__main__':
    main()
