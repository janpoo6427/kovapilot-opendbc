#!/usr/bin/env python3
# KOVA kova_sorfixb_1230 (janpoo 2026-12-30 16:46:11 message 1587738561023709340, 17:26:47 message 1587748775873609731):
# the Denso DNMWR006 front radar of the 2018-2019 Kia Sorento UM (KIA_SORENTO; the 12/30 Sorento answers fwdRadar
# 96400-C5500, kova_sorradar_1230 Q1) sends eight tracked objects at 20 Hz, 0x500-0x507, 8 bytes, on bus 1.
# Source: carrot 86bc2346 (ajouatom/openpilot PR 447) opendbc/dbc/generator/hyundai/hyundai_kia_denso_front_radar.py -
# the same messages, signals, bits, factors and names, so the generated DBC is byte for byte carrot's
# hyundai_kia_denso_front_radar_generated.dbc. Here as generate() for the in-memory DBCs (opendbc/__init__.py
# get_generated_dbcs), as the other generator scripts of this folder.
# 0x508 and up (distance-sorted raw detections without a stable id, carrot) are not defined.
# On the 12/30 Sorento drives (kova_sorradar_1230 3절) LONG_DIST and REL_SPEED read 1.25x too large with these factors
# (standing objects -vRel/vEgo mode 1.25, GPS/vEgo 0.998-1.005): opendbc/car/hyundai/radar_interface.py corrects them
# (DENSO_SCALE 0.8); the definitions here stay carrot's.
# KOVA: 2018~2019 기아 쏘렌토 UM Denso DNMWR006 전방 레이더 트랙 8칸(0x500~0x507, 8바이트, 20 Hz, 버스 1) DBC — carrot 86bc2346
# 생성기와 신호 정의 같음(만들어지는 DBC 바이트까지 같음). 0x508~ 는 정의 안 함. 12/30 쏘렌토 기록에서 거리·상대속도가 1.25배 크게
# 풀려 radar_interface.py 가 0.8 을 곱함(이 정의는 carrot 그대로).

DENSO_START = 0x500
DENSO_COUNT = 8


def generate():
  parts = ["""
VERSION ""


NS_ :
    NS_DESC_
    CM_
    BA_DEF_
    BA_
    VAL_
    CAT_DEF_
    CAT_
    FILTER
    BA_DEF_DEF_
    EV_DATA_
    ENVVAR_DATA_
    SGTYPE_
    SGTYPE_VAL_
    BA_DEF_SGTYPE_
    BA_SGTYPE_
    SIG_TYPE_REF_
    VAL_TABLE_
    SIG_GROUP_
    SIG_VALTYPE_
    SIGTYPE_VALTYPE_
    BO_TX_BU_
    BA_DEF_REL_
    BA_REL_
    BA_DEF_DEF_REL_
    BU_SG_REL_
    BU_EV_REL_
    BU_BO_REL_
    SG_MUL_VAL_

BS_:

BU_: XXX
"""]
  for address in range(DENSO_START, DENSO_START + DENSO_COUNT):
    parts.append(f"""
BO_ {address} RADAR_TRACK_{address:x}: 8 RADAR
 SG_ COUNTER : 7|8@0+ (1,0) [0|255] "" XXX
 SG_ LONG_DIST : 15|16@0+ (0.00625,0) [0|409.59375] "m" XXX
 SG_ LAT_DIST : 31|11@0- (0.0625,0) [-64|63.9375] "m" XXX
 SG_ OBJECT_FLAGS_1 : 36|5@0+ (1,0) [0|31] "" XXX
 SG_ OBJECT_FLAG_2 : 47|1@0+ (1,0) [0|1] "" XXX
 SG_ REL_SPEED : 46|12@0- (0.015625,0) [-32|31.984375] "m/s" XXX
 SG_ OBJECT_STATE : 50|3@0+ (1,0) [0|7] "" XXX
 SG_ OBJECT_DETAIL : 63|8@0+ (1,0) [0|255] "" XXX
""")
  return {"hyundai_kia_denso_front_radar.dbc": "".join(parts)}
