# All testbenches with ModelSim / Questa. Run from sim/:  vsim -c -do run_all.do
if {[file exists work]} { vdel -lib work -all }
vlib work
vlog -sv -work work -f rtl.f ../tb/u01_model.sv {*}[glob ../tb/tb_*.sv]

proc go {tb args} {
    echo "================ $tb"
    vsim -onfinish stop work.$tb {*}$args
    run -all
    quit -sim
}
foreach tb {tb_roi_desc_queue tb_page_splitter tb_sched_cpl tb_fbm_pingpong tb_axi_master_wr tb_read_path} { go $tb }
go tb_u02_top  +FRAMES=3
go tb_u02_u01m +FRAMES=2 +U01_QUIET
go tb_lat      +RLAT=30 +FASTISP
if {[batch_mode]} { quit -f }
