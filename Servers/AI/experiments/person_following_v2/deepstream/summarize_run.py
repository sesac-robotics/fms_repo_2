import json
from pathlib import Path
import sys


def percentile(values, p):
    values = sorted(values)
    if not values:
        return None
    rank = (len(values)-1)*p
    lo = int(rank)
    hi = min(lo+1, len(values)-1)
    return values[lo] + (values[hi]-values[lo])*(rank-lo)


def stats(values):
    return {name: percentile(values, p) for name, p in [('p50', .5), ('p95', .95), ('p99', .99), ('max', 1)]}


def main(path):
    path = Path(path)
    raw = [json.loads(x) for x in (path/'receive.jsonl').read_text().splitlines()]
    sdk = [json.loads(x) for x in (path/'sdk.jsonl').read_text().splitlines()]
    outputs = [x for x in sdk if x['type'] == 'native_output']
    v1 = [json.loads(x) for x in (path/'v1_receive.jsonl').read_text().splitlines()] if (path/'v1_receive.jsonl').exists() else []
    result = dict(sdk_summary=sdk[-1], sdk_received=len(raw), v1_received=len(v1),
                  v1_valid=sum(x['message']['status']=='valid' for x in v1),
                  v1_lost=sum(x['message']['status']=='lost' for x in v1),
                  tracker_residence_ms=stats([x['tracker_residence_ms'] for x in outputs]),
                  original_sensor_capture_e2e_ms=None)
    if raw and 'infer_ingress_monotonic_ns' in raw[0]['sdk']:
        processing = [(x['sdk']['publish_monotonic_ns']-x['sdk']['infer_ingress_monotonic_ns'])/1e6 for x in raw]
        handoff = [(x['receive_monotonic_ns']-x['sdk']['publish_monotonic_ns'])/1e6 for x in raw]
        ingress_receive = [(x['receive_monotonic_ns']-x['sdk']['infer_ingress_monotonic_ns'])/1e6 for x in raw]
        duration = (raw[-1]['sdk']['publish_monotonic_ns']-raw[0]['sdk']['infer_ingress_monotonic_ns'])/1e9
        result.update(infer_ingress_to_publish_ms=stats(processing),
                      sdk_publish_to_receive_ms=stats(handoff),
                      infer_ingress_to_receive_ms=stats(ingress_receive),
                      measured_pipeline_duration_s=duration,
                      completed_frames_per_pipeline_second=len(outputs)/duration)
    if v1:
        result['v1_publish_to_receive_ms_diagnostic_same_host'] = stats([
            (x['received_ns']-x['message']['publish_time_ns'])/1e6 for x in v1])
    decoded = [x for x in raw if x['sdk'].get('decode_ingress_monotonic_ns') is not None]
    result['decode_timestamp_matched_frames'] = len(decoded)
    result['decode_output_to_sdk_receive_ms'] = stats([
        (x['receive_monotonic_ns']-x['sdk']['decode_ingress_monotonic_ns'])/1e6 for x in decoded])
    print(json.dumps(result, indent=2))
    (path/'metrics.json').write_text(json.dumps(result, indent=2))


if __name__ == '__main__':
    main(sys.argv[1])
