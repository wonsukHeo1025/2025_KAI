# KAI
- Team KAI 자율주행팀 github의 root 페이지입니다.

- 인지팀 작업공간: https://github.com/TeamKAI-DL/Perception/tree/main
- 판단팀 작업공간: https://github.com/TeamKAI-DL/Planning/tree/main
- 제어팀 작업공간: https://github.com/TeamKAI-DL/Control/tree/main

## 0. 작업공간 세팅
```
cd

mkdir KAI_ws

cd ~/KAI_ws

git clone --recursive https://github.com/TeamKAI-DL/KAI.git src

cd <파트>

git checkout <이니셜>
```
작업시작
  
## 1. 파트별 분리
a. 각 파트별 서브모듈로 분리하였습니다.

b. 각 파트원들은 파트별 작업공간으로 들어가서 작업하면 됩니다.
  

## 2. 인원별 분리
a. 파트별 서브모듈 폴더로 진입하여 **본인들만의 브랜치**를 로컬에서 파시고 push 하십시오. 모든 작업은 개인 이니셜 브랜치에서 일어나야 할 것입니다. 일단 빈 브랜치 하나 만들고 거기에 파일을 추가하든 하십시오.

b. ★주의사항: **패키지 내부에 .git 폴더**는 아쉽겠지만 **다 삭제**하고 올리셔야 서브모듈가지고 지랄이 나지 않습니다. 버전관리는 개인별 브랜치를 줄기로 하고 가지를 치시든 버전관리를 하시든 하십시요. 

e.g.) Perception 폴더로 들어가서 main 하나만 있었는데 kgm 브랜치를 판 다음 나는 여기서만 작업하고 Perception 폴더에서 푸시할 것임. 

## 3. 패키지별 분리
a. 각 파트별 서브모듈로 들어가면 서브모듈이 아닌, 통으로 올라간 패키지가 있을겁니다. **main 브랜치에는 아무 것도 없게** 하고, 서브모듈에서 **개인 이름으로 브랜치를 판 다음** 개인이 각자 쓸 패키지를 직접 업데이트합니다.

b. 버전 관리는 파트별 서브모듈의 각 인원별 브랜치에서 전체적으로 관리됩니다.

c. 나는 죽어도 패키지별로 버전관리를 해야겠다! -> 개인 워크스페이스에서 따로 자유롭게 작업하시고 **.git 폴더 제외**한 나머지 스크립트 KAI 작업공간에 업데이트하시고 **본인 브랜치에** 커밋해주시면 됩니다~

e.g.) Perception 폴더의 kgm 브랜치로 들어가면 여러 패키지가 있는데 어떤 패키지를 작업하든 git add, commit, push는 kgm 브랜치의 Perception 폴더에서 **자동으로** 일어남. 


## 4. 갱신 및 동기화

a. fetch만 하는거니까 안심하고 실제 업데이트하고싶은 사람의 브랜치는 각 파트로 이동한 다음 checkout 브랜치 명령어로 받아올 수 있습니다. 

```
# 1. KAI 프로젝트 루트로 이동
cd ~/KAI_ws/src

# 2. (선택적이지만 권장) KAI 저장소 자체를 최신 상태로 업데이트
git pull origin main

# 3. 모든 서브모듈의 원격 저장소에서 최신 정보를 가져옵니다 (모든 브랜치 포함).
# --prune 옵션은 원격 저장소에서 삭제된 브랜치를 로컬 원격 추적 브랜치에서도 제거해줍니다.
git submodule foreach 'git fetch origin --prune'

```

