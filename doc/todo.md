matching 里  界面不用管，但是代码里名字不要是 shapeMatch ，nccMatch 而且要正式的名字，用shapematch nccmatch ?  
模板的roi 不一定是矩形，而应该是 mask。主要这个mask 需要用游程编码表示
测试界面要增加 矩形区域绘制roi ，然后把roi内小图做模板，而且可以涂刷，去除roi内一些区域做模板
Dst5 和 Src5 的图片测试，比halcon 慢不少？