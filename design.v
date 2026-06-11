// Multi-clock-domain design: CPU core (clk_cpu @ 500 MHz) +
// peripheral bus (clk_bus @ 100 MHz) with an async FIFO CDC bridge
// and a synchronizer on a reset signal.

module sync_ff #(parameter WIDTH = 1) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire [WIDTH-1:0] d,
    output reg  [WIDTH-1:0] q
);
    reg [WIDTH-1:0] d_meta;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin d_meta <= {WIDTH{1'b0}}; q <= {WIDTH{1'b0}}; end
        else        begin d_meta <= d;              q <= d_meta;        end
    end
endmodule

// Simple FIFO pointer gray-code CDC cell (write → read domain)
module cdc_sync_ptr #(parameter PTR_W = 4) (
    input  wire             clk_dst,
    input  wire             rst_n_dst,
    input  wire [PTR_W-1:0] ptr_src_gray,
    output wire [PTR_W-1:0] ptr_dst_gray
);
    sync_ff #(PTR_W) u_sync (
        .clk  (clk_dst),
        .rst_n(rst_n_dst),
        .d    (ptr_src_gray),
        .q    (ptr_dst_gray)
    );
endmodule

// Async FIFO (write = CPU domain, read = BUS domain)
module async_fifo #(
    parameter DATA_W = 32,
    parameter DEPTH  = 8,
    parameter PTR_W  = 4   // log2(DEPTH)+1
)(
    // Write port (CPU clock)
    input  wire              wclk,
    input  wire              wrst_n,
    input  wire              wen,
    input  wire [DATA_W-1:0] wdata,
    output wire              wfull,
    // Read port (BUS clock)
    input  wire              rclk,
    input  wire              rrst_n,
    input  wire              ren,
    output wire [DATA_W-1:0] rdata,
    output wire              rempty
);
    reg [DATA_W-1:0] mem [0:DEPTH-1];
    reg [PTR_W-1:0]  wptr, rptr;
    wire[PTR_W-1:0]  wptr_gray, rptr_gray;
    wire[PTR_W-1:0]  wptr_gray_sync, rptr_gray_sync;

    // Binary → Gray
    assign wptr_gray = wptr ^ (wptr >> 1);
    assign rptr_gray = rptr ^ (rptr >> 1);

    // Cross pointers
    cdc_sync_ptr #(PTR_W) u_rptr_sync (
        .clk_dst    (wclk),        .rst_n_dst  (wrst_n),
        .ptr_src_gray(rptr_gray),  .ptr_dst_gray(rptr_gray_sync)
    );
    cdc_sync_ptr #(PTR_W) u_wptr_sync (
        .clk_dst    (rclk),        .rst_n_dst  (rrst_n),
        .ptr_src_gray(wptr_gray),  .ptr_dst_gray(wptr_gray_sync)
    );

    assign wfull  = (wptr_gray == {~rptr_gray_sync[PTR_W-1:PTR_W-2], rptr_gray_sync[PTR_W-3:0]});
    assign rempty = (rptr_gray == wptr_gray_sync);
    assign rdata  = mem[rptr[PTR_W-2:0]];

    always @(posedge wclk or negedge wrst_n)
        if (!wrst_n) wptr <= 0;
        else if (wen && !wfull) begin
            mem[wptr[PTR_W-2:0]] <= wdata;
            wptr <= wptr + 1;
        end

    always @(posedge rclk or negedge rrst_n)
        if (!rrst_n) rptr <= 0;
        else if (ren && !rempty)
            rptr <= rptr + 1;
endmodule

// CPU-domain datapath: simple accumulator + status register
module cpu_core (
    input  wire        clk_cpu,
    input  wire        rst_cpu_n,
    input  wire [31:0] cpu_din,
    input  wire        cpu_wen,
    output reg  [31:0] cpu_accum,
    output reg         cpu_valid
);
    always @(posedge clk_cpu or negedge rst_cpu_n) begin
        if (!rst_cpu_n) begin cpu_accum <= 32'h0; cpu_valid <= 1'b0; end
        else if (cpu_wen) begin
            cpu_accum <= cpu_accum + cpu_din;
            cpu_valid <= 1'b1;
        end else
            cpu_valid <= 1'b0;
    end
endmodule

// Bus-domain peripheral: register file
module bus_peripheral (
    input  wire        clk_bus,
    input  wire        rst_bus_n,
    input  wire [31:0] bus_rdata,
    input  wire        bus_ren,
    output reg  [31:0] bus_reg0,
    output reg  [31:0] bus_reg1,
    output reg         bus_int         // interrupt to CPU (async signal, needs CDC)
);
    reg [1:0] cnt;
    always @(posedge clk_bus or negedge rst_bus_n) begin
        if (!rst_bus_n) begin
            bus_reg0 <= 32'h0; bus_reg1 <= 32'h0;
            bus_int  <= 1'b0;  cnt <= 2'h0;
        end else if (bus_ren) begin
            bus_reg0 <= bus_rdata;
            bus_reg1 <= bus_reg1 + 1;
            cnt      <= cnt + 1;
            bus_int  <= (cnt == 2'b11);
        end else
            bus_int <= 1'b0;
    end
endmodule

// Top-level: ties CPU + FIFO + BUS peripheral together
// with a synchronized interrupt path bus→cpu
module top_multiclock (
    input  wire        clk_cpu,
    input  wire        clk_bus,
    input  wire        rst_n,          // async active-low reset (common)
    // CPU-side inputs
    input  wire [31:0] cpu_din,
    input  wire        cpu_wen,
    // Bus-side inputs
    input  wire        bus_ren,
    // Outputs
    output wire [31:0] cpu_accum,
    output wire        cpu_valid,
    output wire [31:0] bus_reg0,
    output wire [31:0] bus_reg1,
    output wire        cpu_int_sync    // bus interrupt synchronized to cpu domain
);
    // CDC-synchronized resets per domain
    wire rst_cpu_n, rst_bus_n;
    sync_ff #(1) u_rst_cpu (clk_cpu, rst_n, 1'b1, rst_cpu_n);
    sync_ff #(1) u_rst_bus (clk_bus, rst_n, 1'b1, rst_bus_n);

    // CPU core
    wire [31:0] cpu_accum_w;
    wire        cpu_valid_w;
    cpu_core u_cpu (
        .clk_cpu  (clk_cpu),  .rst_cpu_n(rst_cpu_n),
        .cpu_din  (cpu_din),  .cpu_wen  (cpu_wen),
        .cpu_accum(cpu_accum_w), .cpu_valid(cpu_valid_w)
    );
    assign cpu_accum = cpu_accum_w;
    assign cpu_valid = cpu_valid_w;

    // Async FIFO: CPU writes, BUS reads
    wire [31:0] fifo_rdata;
    wire        fifo_rempty, fifo_wfull;
    async_fifo #(.DATA_W(32),.DEPTH(8),.PTR_W(4)) u_fifo (
        .wclk  (clk_cpu),   .wrst_n(rst_cpu_n),
        .wen   (cpu_valid_w && !fifo_wfull),
        .wdata (cpu_accum_w),
        .wfull (fifo_wfull),
        .rclk  (clk_bus),   .rrst_n(rst_bus_n),
        .ren   (bus_ren && !fifo_rempty),
        .rdata (fifo_rdata),
        .rempty(fifo_rempty)
    );

    // Bus peripheral
    wire bus_int;
    bus_peripheral u_bus (
        .clk_bus  (clk_bus),  .rst_bus_n(rst_bus_n),
        .bus_rdata(fifo_rdata), .bus_ren  (bus_ren && !fifo_rempty),
        .bus_reg0 (bus_reg0), .bus_reg1 (bus_reg1),
        .bus_int  (bus_int)
    );

    // Synchronize bus interrupt into CPU domain
    sync_ff #(1) u_int_sync (clk_cpu, rst_cpu_n, bus_int, cpu_int_sync);
endmodule
