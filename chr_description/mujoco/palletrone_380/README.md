# Palletrone 380 XL430

The two MJCF files, 84 STL meshes and CINE77 bench table describe the bare airframe.
The ROS 2 loader adds the floor grid, extends the four flight servos to ±45° and,
when selected, mounts the XM430 bracket, gripper and counterweight.
The supplied mechanical clearance check covered ±30° only.

## 모델 원본에 기재된 참고 자료

- CINE77 KV977의 치수, 질량, C10.5×5×3 조합의 RPM·추력·토크는 제조사 표를 사용했다. [LIGPOWER CINE77](https://www.ligpower.com/product/fpv-motor-cine77.html)
- 프로펠러 허브·질량·피치·최대 블레이드 폭은 C10.5×5 제품 표를 사용했다. [T-Motor Hobby 프로펠러 사양](https://www.tmotorhobby.com/mobile/goods.php?id=1354)
- XL430-W250-T의 질량·토크·속도, 신형 조립 STEP과 치수 도면, 질량중심·관성 텐서는 ROBOTIS 자료를 사용했다. [XL430-W250-T](https://emanual.robotis.com/docs/kr/dxl/x/xl430-w250/) · [신형 STEP](https://www.robotis.com/service/download.php?no=773) · [제조사 도면](https://www.robotis.com/service/download.php?no=772) · [참고 관성표](https://www.robotis.com/service/download.php?no=2134)
- 위치 서보 및 site에 가하는 국부 힘·토크의 규약은 MuJoCo XML 문서를 따른다. [MuJoCo XML reference](https://mujoco.readthedocs.io/en/3.6.0/XMLreference.html)
