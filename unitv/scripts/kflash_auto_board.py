# kendryte210 プラットフォームは kflash に "-B <ボード名>" を必ず渡すが、
# UnitV 用のボード名はない。-B を外して kflash にリセット方法を自動判定させる。
Import("env")

env.Replace(UPLOADERFLAGS=["-p", "$UPLOAD_PORT", "-b", "$UPLOAD_SPEED"])
