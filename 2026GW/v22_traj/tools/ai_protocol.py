"""LQ20 wire protocol. Standard library only; reusable offline decoder."""
import binascii
import struct

SYNC = b'\xa5\x5a'
FIELDS = ('time_ms', 'adc_sequence', 'accepted_count', 'status', 'warnings_current',
          'warnings_latched', 'adc', 'angle_cdeg', 'target_cdeg', 'velocity_cdeg_s',
          'arm_velocity_cdeg_s', 'encoder_count', 'speed_reference_cdeg_s',
          'speed_offset_cdeg', 'inner_error_cdeg', 'inner_integral_permille',
          'duty_permille', 'applied_permille', 'energy_percent', 'cfg_revision',
          'reply_drop', 'telemetry_drop', 'position_error_cdeg', 'position_term_cdeg',
          'arm_relative_cdeg', 'arm_reference_cdeg', 'raw_angle_cdeg', 'encoder_origin')
SIGNED = set(range(7, 18)) | set(range(22, 28))

def crc16(data):
    return binascii.crc_hqx(data, 0xffff)

def signed32(value):
    return value - 0x100000000 if value >= 0x80000000 else value

def frame(kind, words):
    data = struct.pack('<BBH', 2, kind, len(words)*4)
    data += struct.pack('<'+'I'*len(words), *(v & 0xffffffff for v in words))
    return SYNC + data + struct.pack('<H', crc16(data))

class Decoder:
    def __init__(self):
        self.buffer = bytearray()
        self.crc_errors = self.header_errors = self.discarded_bytes = self.frames = 0

    def feed(self, data):
        self.buffer.extend(data)
        result = []
        while True:
            at = self.buffer.find(SYNC)
            if at < 0:
                keep = 1 if self.buffer[-1:] == b'\xa5' else 0
                self.discarded_bytes += len(self.buffer)-keep
                self.buffer[:] = self.buffer[-keep:] if keep else b''
                break
            if at:
                self.discarded_bytes += at
                del self.buffer[:at]
            if len(self.buffer) < 6:
                break
            version, kind, size = struct.unpack_from('<BBH', self.buffer, 2)
            if version != 2 or (kind, size) not in ((1, 112), (2, 16)):
                self.header_errors += 1
                self.discarded_bytes += 1
                del self.buffer[0]
                continue
            total = size+8
            if len(self.buffer) < total:
                break
            raw = bytes(self.buffer[:total])
            if crc16(raw[2:-2]) != struct.unpack_from('<H', raw, total-2)[0]:
                self.crc_errors += 1
                self.discarded_bytes += 1
                del self.buffer[0]
                continue
            del self.buffer[:total]
            self.frames += 1
            words = struct.unpack('<'+'I'*(size//4), raw[6:-2])
            if kind == 1:
                item = dict(zip(FIELDS, (signed32(v) if i in SIGNED else v for i, v in enumerate(words))))
                status = item['status']
                for bit, name in enumerate(('running', 'calibrated', 'fresh', 'saturated', 'speed_active',
                                             'motor_enable', 'sensor_gap', 'bridge_blanking')):
                    item[name] = bool(status & (1 << bit))
                item['mode'] = (status >> 8) & 7
                item['phase'] = (status >> 11) & 7
                item['start_denied'] = (status >> 16) & 255
                item['lqr_position_tracking'] = bool(status & (1 << 24))
                item['lqr_position_limited'] = bool(status & (1 << 25))
                item['converged'] = bool(status & (1 << 27))
                item['prediction_only'] = bool(status & (1 << 26))
                item['angle_error_deg'] = ((item['angle_cdeg']-item['target_cdeg']+18000) % 36000-18000)/100
                for source, dest, scale in (
                    ('angle_cdeg', 'angle_deg', 100), ('target_cdeg', 'target_deg', 100),
                    ('velocity_cdeg_s', 'velocity_deg_s', 100), ('arm_velocity_cdeg_s', 'arm_velocity_deg_s', 100),
                    ('speed_reference_cdeg_s', 'speed_reference_deg_s', 100), ('speed_offset_cdeg', 'speed_offset_deg', 100),
                    ('inner_error_cdeg', 'inner_error_deg', 100), ('inner_integral_permille', 'inner_integral_percent', 10),
                    ('duty_permille', 'duty_percent', 10), ('applied_permille', 'applied_percent', 10)):
                    item[dest] = item[source]/scale
                for key in ('position_error', 'position_term', 'arm_relative', 'arm_reference', 'raw_angle'):
                    item[key+'_deg'] = item[key+'_cdeg']/100
                item['arm_rpm']=item['arm_velocity_cdeg_s']/600
                item['rod_rpm']=item['velocity_cdeg_s']/600
                item['speed_error_deg_s'] = (item['speed_reference_cdeg_s']-item['arm_velocity_cdeg_s'])/100
            else:
                item = dict(zip(('command', 'index', 'value', 'error'), words))
                item['value'] = signed32(item['value'])
            result.append({'type': 'telemetry' if kind == 1 else 'reply', **item})
        return result

# L20 exposed tuning registry; fixed design constants are read-only.
import json
from pathlib import Path
_REGISTRY=json.loads((Path(__file__).parent/'parameters.json').read_text(encoding='utf-8'))
PARAMS={n:(v['index'],v['minimum'],v['maximum'],v['scale']) for n,v in _REGISTRY.items()}
PARAMETER_COUNT=64
FIRMWARE_ID=0x4c513230
STOPPED_ONLY={'EFILT'}
LIVE_TUNABLE=set(PARAMS)-STOPPED_ONLY
def parameter_command(text):
    from station import command
    name,value,p=command(text)
    return dict(text=f'{name} {value}',name=name,value=value,index=p['index'],stored_value=value*p['scale'],stopped_only=name in STOPPED_ONLY)
