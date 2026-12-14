"""Windows 실행 메뉴와 직접 실행에서 사용하는 짧은 진입 파일.

알고리즘은 vacuum/에 역할별로 나누었다. 처음 읽을 때에는
model.py → search.py → decomposition.py → planners.py 순서를 권장한다.
"""

from vacuum.cli import main

if __name__ == "__main__":
    main()
