/*
 * 学習済みモデル（kmodel v3）をファームウェアに埋め込む。
 * K210 は起動時にファームウェア全体を SRAM に読み込むので、モデルは最初から
 * メモリ上にあり、SDカードからの読み込みもモデルの切り替え待ちも不要になる。
 *
 * モデルを入れ替えるときは models/ のファイルを置き換えて再ビルドする。
 */

    .section .rodata.models, "a"

    .balign 128
    .global g_model1_kmodel
g_model1_kmodel:
    .incbin "models/model1.kmodel"
    .global g_model1_kmodel_end
g_model1_kmodel_end:

    .balign 128
    .global g_model2_kmodel
g_model2_kmodel:
    .incbin "models/model2.kmodel"
    .global g_model2_kmodel_end
g_model2_kmodel_end:
