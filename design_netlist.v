// Gate-level netlist for top_multiclock (flattened, simplified)
// Hand-crafted to match the Liberty cells in simple.lib.
// Covers the key timing paths:
//   - cpu_din → cpu_accum (accumulator critical path, clk_cpu)
//   - cpu_accum → FIFO wptr gray (binary→gray XOR tree, clk_cpu)
//   - FIFO rptr sync → rptr_gray_sync (two-FF synchronizer, clk_cpu)
//   - FIFO rdata → bus_reg0 (bus datapath, clk_bus)
//   - bus_reg1 counter (bus domain)
//   - bus_int → cpu_int_sync (CDC synchronizer, clk_cpu)
//   - rst_n → synchronized resets (both domains)

`timescale 1ns/1ps

module top_multiclock (
    input  wire        clk_cpu,
    input  wire        clk_bus,
    input  wire        rst_n,
    input  wire [31:0] cpu_din,
    input  wire        cpu_wen,
    input  wire        bus_ren,
    output wire [31:0] cpu_accum,
    output wire        cpu_valid,
    output wire [31:0] bus_reg0,
    output wire [31:0] bus_reg1,
    output wire        cpu_int_sync
);

    // ---------------------------------------------------------------
    // Reset synchronizers (sync_ff, 2 stages each domain)
    // ---------------------------------------------------------------
    wire rst_cpu_meta, rst_cpu_n;
    wire rst_bus_meta, rst_bus_n;

    DFFASRX1 u_rst_cpu_s1 (.D(1'b1), .CK(clk_cpu), .RN(rst_n), .Q(rst_cpu_meta), .QN());
    DFFASRX1 u_rst_cpu_s2 (.D(rst_cpu_meta), .CK(clk_cpu), .RN(rst_n), .Q(rst_cpu_n), .QN());

    DFFASRX1 u_rst_bus_s1 (.D(1'b1), .CK(clk_bus), .RN(rst_n), .Q(rst_bus_meta), .QN());
    DFFASRX1 u_rst_bus_s2 (.D(rst_bus_meta), .CK(clk_bus), .RN(rst_n), .Q(rst_bus_n), .QN());

    // ---------------------------------------------------------------
    // CPU accumulator: 32-bit ripple-carry adder + registers
    // (only bits [3:0] expanded for illustration; higher bits stubbed)
    // ---------------------------------------------------------------
    wire [31:0] accum_d, accum_q;
    wire [32:0] carry;
    assign carry[0] = 1'b0;

    genvar i;
    generate
        for (i = 0; i < 32; i = i + 1) begin : gen_adder
            wire sum_w, co_w;
            ADDFHX1 u_fa (
                .A (accum_q[i]),
                .B (cpu_din[i]),
                .CI(carry[i]),
                .S (accum_d[i]),
                .CO(carry[i+1])
            );
        end
    endgenerate

    // Mux: accumulate when cpu_wen=1, hold when 0
    wire [31:0] accum_mux;
    generate
        for (i = 0; i < 32; i = i + 1) begin : gen_mux
            MUX2X1 u_mux (
                .A  (accum_q[i]),   // hold path
                .B  (accum_d[i]),   // accumulate path
                .SEL(cpu_wen),
                .Y  (accum_mux[i])
            );
        end
    endgenerate

    generate
        for (i = 0; i < 32; i = i + 1) begin : gen_accum
            DFFASRX1 u_accum_ff (
                .D  (accum_mux[i]),
                .CK (clk_cpu),
                .RN (rst_cpu_n),
                .Q  (accum_q[i]),
                .QN ()
            );
        end
    endgenerate
    assign cpu_accum = accum_q;

    // cpu_valid register
    DFFASRX1 u_valid_ff (
        .D  (cpu_wen),
        .CK (clk_cpu),
        .RN (rst_cpu_n),
        .Q  (cpu_valid),
        .QN ()
    );

    // ---------------------------------------------------------------
    // FIFO write pointer (4-bit binary + gray) — CPU domain
    // ---------------------------------------------------------------
    wire [3:0] wptr_q;
    wire [3:0] wptr_d;
    wire       fifo_wfull;

    // wptr increment (simple ripple adder, 4 bits)
    wire [4:0] wptr_carry;
    wire [3:0] wptr_sum;
    assign wptr_carry[0] = cpu_wen & cpu_valid & ~fifo_wfull; // enable
    generate
        for (i = 0; i < 4; i = i + 1) begin : gen_wptr_adder
            ADDFHX1 u_wfa (
                .A (wptr_q[i]),
                .B (1'b0),
                .CI(wptr_carry[i]),
                .S (wptr_sum[i]),
                .CO(wptr_carry[i+1])
            );
        end
    endgenerate

    generate
        for (i = 0; i < 4; i = i + 1) begin : gen_wptr_ff
            DFFASRX1 u_wptr_ff (
                .D  (wptr_sum[i]),
                .CK (clk_cpu),
                .RN (rst_cpu_n),
                .Q  (wptr_q[i]),
                .QN ()
            );
        end
    endgenerate

    // Binary → Gray (XOR tree)
    wire [3:0] wptr_gray;
    assign wptr_gray[3] = wptr_q[3];
    XOR2X1 u_wg2 (.A(wptr_q[3]), .B(wptr_q[2]), .Y(wptr_gray[2]));
    XOR2X1 u_wg1 (.A(wptr_q[2]), .B(wptr_q[1]), .Y(wptr_gray[1]));
    XOR2X1 u_wg0 (.A(wptr_q[1]), .B(wptr_q[0]), .Y(wptr_gray[0]));

    // ---------------------------------------------------------------
    // FIFO read pointer (4-bit binary + gray) — BUS domain
    // ---------------------------------------------------------------
    wire [3:0] rptr_q;
    wire       fifo_rempty;
    wire [4:0] rptr_carry;
    wire [3:0] rptr_sum;
    assign rptr_carry[0] = bus_ren & ~fifo_rempty;

    generate
        for (i = 0; i < 4; i = i + 1) begin : gen_rptr_adder
            ADDFHX1 u_rfa (
                .A (rptr_q[i]),
                .B (1'b0),
                .CI(rptr_carry[i]),
                .S (rptr_sum[i]),
                .CO(rptr_carry[i+1])
            );
        end
    endgenerate

    generate
        for (i = 0; i < 4; i = i + 1) begin : gen_rptr_ff
            DFFASRX1 u_rptr_ff (
                .D  (rptr_sum[i]),
                .CK (clk_bus),
                .RN (rst_bus_n),
                .Q  (rptr_q[i]),
                .QN ()
            );
        end
    endgenerate

    wire [3:0] rptr_gray;
    assign rptr_gray[3] = rptr_q[3];
    XOR2X1 u_rg2 (.A(rptr_q[3]), .B(rptr_q[2]), .Y(rptr_gray[2]));
    XOR2X1 u_rg1 (.A(rptr_q[2]), .B(rptr_q[1]), .Y(rptr_gray[1]));
    XOR2X1 u_rg0 (.A(rptr_q[1]), .B(rptr_q[0]), .Y(rptr_gray[0]));

    // ---------------------------------------------------------------
    // CDC synchronizers: rptr_gray → wclk (CPU), wptr_gray → rclk (BUS)
    // ---------------------------------------------------------------
    wire [3:0] rptr_gray_meta, rptr_gray_sync;
    wire [3:0] wptr_gray_meta, wptr_gray_sync;

    generate
        for (i = 0; i < 4; i = i + 1) begin : gen_rptr_sync
            DFFASRX1 u_rps1 (.D(rptr_gray[i]),      .CK(clk_cpu), .RN(rst_cpu_n), .Q(rptr_gray_meta[i]), .QN());
            DFFASRX1 u_rps2 (.D(rptr_gray_meta[i]), .CK(clk_cpu), .RN(rst_cpu_n), .Q(rptr_gray_sync[i]), .QN());
        end
    endgenerate

    generate
        for (i = 0; i < 4; i = i + 1) begin : gen_wptr_sync
            DFFASRX1 u_wps1 (.D(wptr_gray[i]),      .CK(clk_bus), .RN(rst_bus_n), .Q(wptr_gray_meta[i]), .QN());
            DFFASRX1 u_wps2 (.D(wptr_gray_meta[i]), .CK(clk_bus), .RN(rst_bus_n), .Q(wptr_gray_sync[i]), .QN());
        end
    endgenerate

    // Full / Empty flags (combinational from synced pointers)
    wire wfull_xnor3, wfull_xnor2;
    // wfull = wptr_gray == {~rptr_gray_sync[3:2], rptr_gray_sync[1:0]}
    wire rg3n, rg2n;
    INVX1 u_rg3inv (.A(rptr_gray_sync[3]), .Y(rg3n));
    INVX1 u_rg2inv (.A(rptr_gray_sync[2]), .Y(rg2n));

    wire eq3, eq2, eq1, eq0;
    XOR2X1 u_eq3 (.A(wptr_gray[3]), .B(rg3n),             .Y(eq3));
    XOR2X1 u_eq2 (.A(wptr_gray[2]), .B(rg2n),             .Y(eq2));
    XOR2X1 u_eq1 (.A(wptr_gray[1]), .B(rptr_gray_sync[1]),.Y(eq1));
    XOR2X1 u_eq0 (.A(wptr_gray[0]), .B(rptr_gray_sync[0]),.Y(eq0));

    wire eq3n, eq2n, eq1n, eq0n;
    INVX1 u_e3i (.A(eq3), .Y(eq3n));
    INVX1 u_e2i (.A(eq2), .Y(eq2n));
    INVX1 u_e1i (.A(eq1), .Y(eq1n));
    INVX1 u_e0i (.A(eq0), .Y(eq0n));

    wire and_e32, and_e10, and_e3210;
    AND2X1 u_a32  (.A(eq3n), .B(eq2n),    .Y(and_e32));
    AND2X1 u_a10  (.A(eq1n), .B(eq0n),    .Y(and_e10));
    AND2X1 u_aall (.A(and_e32), .B(and_e10), .Y(and_e3210));
    assign fifo_wfull = and_e3210;

    wire emq3, emq2, emq1, emq0;
    XOR2X1 u_em3 (.A(rptr_gray[3]), .B(wptr_gray_sync[3]), .Y(emq3));
    XOR2X1 u_em2 (.A(rptr_gray[2]), .B(wptr_gray_sync[2]), .Y(emq2));
    XOR2X1 u_em1 (.A(rptr_gray[1]), .B(wptr_gray_sync[1]), .Y(emq1));
    XOR2X1 u_em0 (.A(rptr_gray[0]), .B(wptr_gray_sync[0]), .Y(emq0));

    wire emq3n, emq2n, emq1n, emq0n;
    INVX1 u_em3i (.A(emq3), .Y(emq3n));
    INVX1 u_em2i (.A(emq2), .Y(emq2n));
    INVX1 u_em1i (.A(emq1), .Y(emq1n));
    INVX1 u_em0i (.A(emq0), .Y(emq0n));

    wire and_em32, and_em10;
    AND2X1 u_em32  (.A(emq3n), .B(emq2n),    .Y(and_em32));
    AND2X1 u_em10  (.A(emq1n), .B(emq0n),    .Y(and_em10));
    AND2X1 u_emall (.A(and_em32), .B(and_em10), .Y(fifo_rempty));

    // ---------------------------------------------------------------
    // Bus peripheral: bus_reg0 (captures FIFO data), bus_reg1 (counter)
    // ---------------------------------------------------------------
    wire [31:0] bus_reg0_d, bus_reg0_q;
    wire [31:0] bus_reg1_d, bus_reg1_q;

    // bus_reg0 = rdata from FIFO mem (modelled as cpu_accum passthrough for STA)
    // FIFO memory read (treated as combinational for this netlist)
    // rdata is at rptr_q address — modelled as buffers of accum_q
    generate
        for (i = 0; i < 32; i = i + 1) begin : gen_rdata
            wire rdata_w;
            BUFX4 u_rdbuf (.A(accum_q[i]), .Y(rdata_w));
            DFFASRX1 u_breg0 (
                .D  (rdata_w),
                .CK (clk_bus),
                .RN (rst_bus_n),
                .Q  (bus_reg0_q[i]),
                .QN ()
            );
        end
    endgenerate
    assign bus_reg0 = bus_reg0_q;

    // bus_reg1 = counter (32-bit ripple adder)
    wire [32:0] bcarry;
    wire [31:0] breg1_sum;
    assign bcarry[0] = bus_ren & ~fifo_rempty;

    generate
        for (i = 0; i < 32; i = i + 1) begin : gen_breg1_adder
            ADDFHX1 u_bfa (
                .A (bus_reg1_q[i]),
                .B (1'b0),
                .CI(bcarry[i]),
                .S (breg1_sum[i]),
                .CO(bcarry[i+1])
            );
        end
    endgenerate

    generate
        for (i = 0; i < 32; i = i + 1) begin : gen_breg1_ff
            DFFASRX1 u_breg1_ff (
                .D  (breg1_sum[i]),
                .CK (clk_bus),
                .RN (rst_bus_n),
                .Q  (bus_reg1_q[i]),
                .QN ()
            );
        end
    endgenerate
    assign bus_reg1 = bus_reg1_q;

    // ---------------------------------------------------------------
    // Bus interrupt generation (2-bit counter, assert at cnt==11)
    // ---------------------------------------------------------------
    wire [1:0] cnt_q, cnt_d;
    wire [2:0] ccarry;
    assign ccarry[0] = bus_ren & ~fifo_rempty;

    ADDFHX1 u_cfa0 (.A(cnt_q[0]), .B(1'b0), .CI(ccarry[0]), .S(cnt_d[0]), .CO(ccarry[1]));
    ADDFHX1 u_cfa1 (.A(cnt_q[1]), .B(1'b0), .CI(ccarry[1]), .S(cnt_d[1]), .CO(ccarry[2]));

    DFFASRX1 u_cnt0 (.D(cnt_d[0]), .CK(clk_bus), .RN(rst_bus_n), .Q(cnt_q[0]), .QN());
    DFFASRX1 u_cnt1 (.D(cnt_d[1]), .CK(clk_bus), .RN(rst_bus_n), .Q(cnt_q[1]), .QN());

    // bus_int = cnt[1] & cnt[0] & bus_ren (combinational)
    wire cnt_and, bus_int;
    AND2X1 u_cand1 (.A(cnt_q[1]), .B(cnt_q[0]), .Y(cnt_and));
    AND2X1 u_cand2 (.A(cnt_and),  .B(bus_ren),  .Y(bus_int));

    // ---------------------------------------------------------------
    // CDC synchronizer: bus_int → cpu domain (2-stage sync_ff)
    // ---------------------------------------------------------------
    wire bus_int_meta;
    DFFASRX1 u_int_sync1 (.D(bus_int),      .CK(clk_cpu), .RN(rst_cpu_n), .Q(bus_int_meta),  .QN());
    DFFASRX1 u_int_sync2 (.D(bus_int_meta), .CK(clk_cpu), .RN(rst_cpu_n), .Q(cpu_int_sync),  .QN());

endmodule
