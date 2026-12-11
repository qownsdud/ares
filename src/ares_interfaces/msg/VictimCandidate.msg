# ③ 조난자 후보: AI 비전 → 관제 UI · 로봇 관제(mission_fsm)
# 같은 사람이면 같은 id 로 다시 보내도 된다 (받는 쪽은 id 로 중복을 거른다).
uint32 id                               # 후보 번호 (보내는 쪽이 붙인다, 임무 안에서 고유)
geometry_msgs/PoseStamped pose          # map 좌표, header.stamp = 탐지 시각
float32 confidence                      # 0.0 ~ 1.0
string source                           # thermal / depth / rgb / fake ... (모르면 "")
sensor_msgs/CompressedImage snapshot    # 후보 영상 한 장 (jpeg/png). 없으면 data 비움
