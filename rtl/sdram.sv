//
// sdram.v
//
// sdram controller implementation
// Copyright (c) 2018 Sorgelig
//
// Based on sdram module by Till Harbaum
//
// This source file is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published
// by the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This source file is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.
//
// MEGA65 (SMS for MEGA65 P2): the IS42S16320F-6 of the MEGA65 R6 on clk_sys (53.693 MHz,
// 18.62 ns), CL2, burst 1, with the datasheet's timing everywhere. The CPU sees the same timing
// as with the MiSTer controller: a slot starts with clkref (ce_cpu, every 15 or 16 clk), a read
// is taken when rd rose since the slot before, and its byte is in dout 8 clk after the clkref
// edge, 7 clk before the Z80 takes it (T80s samples DI one CPU clock after it pulled RD_n low).
// What changed against MiSTer, and why (the fixes of the MSX and PC Engine forks for MEGA65):
//   * precharge: READ / WRITE without auto precharge, an explicit PRECHARGE of the bank at q = 5
//     (ACTIVE -> PRECHARGE 74.5 ns >= tRAS 42; WRITE -> PRECHARGE 37.2 >= tDPL 12). With the
//     auto precharge of MiSTer the start of the precharge is not bound to tRAS by the datasheet.
//   * refresh: in a slot at q = 7, when one is due (every 320 clk = 5.96 us; 8192 rows in 64 ms
//     need one every 7.81 us), tRP 37.2 ns after the PRECHARGE; the next ACTIVE comes 9 clk
//     (168 ns >= tRC 60) later or more. MiSTer refreshes in every slot without an access and
//     none while the CPU reads in every slot. clkref never stops in this core (ce_cpu runs
//     through pause and reset), so a slot comes every 15 or 16 clk: the longest gap is 336 clk.
//   * the slot counter q stops at 15 instead of wrapping around (MiSTer: an AUTO REFRESH or an
//     ACTIVE at q = 1 of a free running slot); clkref starts a slot only once q >= 8
//   * the power-up sequence of the datasheet: 141 us of NOP, PRECHARGE ALL, 8 AUTO REFRESH,
//     LOAD MODE (MiSTer: 3 us, PRECHARGE, LOAD MODE, then the refreshes); requests wait (a
//     download byte gets its we_ack after the power-up, a read gives FFh)
//   * the pins: every output from a register meant for the I/O cell, one output enable per DQ
//     pin, DQML / DQMH from their own registers (MiSTer wires them to A12 / A11, which still
//     carry the masks), nCS starts high (no LOAD MODE with nCS low before the first clk edge),
//     SDRAM_DQ driven by assigns (Vivado allows no procedural assignment to an inout port)
//   * DQ_CLK: see the parameter
//   * dout is a register (MiSTer: a mux on the read data register), set at q = 7
//   * everything declared at module scope (xsim makes a variable declared with an initializer
//     inside an always block automatic)
// The slot (q, clk edges after the clkref edge; the request is taken 1 clk after the edge where
// the Z80 changed RD_n):
//   q = 0  take the request: a download byte (we != we_ack) first, else a CPU read
//   q = 1  ACTIVE (row a[21:9], bank a[24:23])
//   q = 3  READ / WRITE, column {a[22], a[8:1]}, A10 = 0, DQM masks the other byte of a write
//   q = 5  PRECHARGE         q = 6  read data taken (3 clk after the READ, as MiSTer)
//   q = 7  dout, rd_rdy, we_ack; AUTO REFRESH when due

module sdram #(
	// 1: a pad register samples SDRAM_DQ on clk_dq, the controller takes it on the next clk edge
	// (MEGA65: clk_dq is clk at 180 degrees, so the pads sample the data of a READ 2.5 clk after
	// it, the middle of the window of the chip clock at 206.6 degrees: see CORE/CORE.xdc of
	// SMS-MEGA65); 0: SDRAM_DQ is sampled on clk, as on MiSTer, and clk_dq is not used
	parameter DQ_CLK = 0
)
(

	// interface to the MT48LC16M16 chip
	inout      [15:0] SDRAM_DQ,   // 16 bit bidirectional data bus
	output reg [12:0] SDRAM_A = 13'd0, // 13 bit multiplexed address bus
	output            SDRAM_DQML, // byte mask
	output            SDRAM_DQMH, // byte mask
	output reg  [1:0] SDRAM_BA = 2'd0, // four banks
	output            SDRAM_nCS,  // a single chip select
	output            SDRAM_nWE,  // write enable
	output            SDRAM_nRAS, // row address select
	output            SDRAM_nCAS, // columns address select
	output            SDRAM_CKE,

	// cpu/chipset interface
	input             init,			// init signal after FPGA config to initialize RAM
	input             clk,			// sdram is accessed at up to 128MHz
	input             clk_dq,       // DQ_CLK = 1: the clock of the read data pad register
	input             clkref,		// reference clock to sync to

	input      [24:0] raddr,      // 25 bit byte address
	input             rd,         // cpu/chipset requests read
	output reg        rd_rdy = 1,
	output reg  [7:0] dout = 8'hFF,	// data output to chipset/cpu

	input      [24:0] waddr,      // 25 bit byte address
	input       [7:0] din,			// data input from chipset/cpu
	input             we,         // cpu/chipset requests write
	output reg        we_ack = 0
);

localparam BURST_LENGTH   = 3'b000; // 000=1, 001=2, 010=4, 011=8
localparam ACCESS_TYPE    = 1'b0;   // 0=sequential, 1=interleaved
localparam CAS_LATENCY    = 3'd2;   // 2/3 allowed
localparam OP_MODE        = 2'b00;  // only 00 (standard operation) allowed
localparam NO_WRITE_BURST = 1'b1;   // 0= write burst enabled, 1=only single access write

localparam MODE = { 3'b000, NO_WRITE_BURST, OP_MODE, CAS_LATENCY, ACCESS_TYPE, BURST_LENGTH};

// the slot (q)
localparam STATE_IDLE  = 4'd0;   // take the request
localparam STATE_START = 4'd1;   // ACTIVE
localparam STATE_CONT  = 4'd3;   // READ / WRITE (tRCD 37.2 ns)
localparam STATE_PRE   = 4'd5;   // PRECHARGE (tRAS 74.5, tDPL 37.2 ns)
localparam STATE_READY = 4'd7;   // dout / rd_rdy / we_ack, REFRESH when due (tRP 37.2 ns)
localparam STATE_FREE  = 4'd15;  // no slot: q stops here

localparam CMD_NOP             = 3'b111;
localparam CMD_BURST_TERMINATE = 3'b110;
localparam CMD_READ            = 3'b101;
localparam CMD_WRITE           = 3'b100;
localparam CMD_ACTIVE          = 3'b011;
localparam CMD_PRECHARGE       = 3'b010;
localparam CMD_AUTO_REFRESH    = 3'b001;
localparam CMD_LOAD_MODE       = 3'b000;

// power-up: 7560 clk (140.8 us) NOP, PRECHARGE ALL, 8 x AUTO REFRESH 8 clk apart, LOAD MODE,
// 4 clk to the first slot
localparam [13:0] INIT_PRE  = 14'd7560;
localparam [13:0] INIT_LMR  = INIT_PRE + 14'd72;
localparam [13:0] INIT_DONE = INIT_PRE + 14'd76;
// refresh: due after 320 clk (5.96 us), done at q = 7 of the next slot
localparam  [9:0] RFSH_DUE  = 10'd320;

// pin registers (MEGA65: all of them for the I/O cells, see CORE.xdc)
reg  [2:0] command = CMD_NOP;
reg        chip = 1'b1;              // nCS: deselected until the power-up sequence starts
(* IOB = "TRUE" *) reg [15:0] dq_out = 16'h0000;
(* IOB = "TRUE" *) reg [15:0] dq_oe = 16'h0000;
(* IOB = "TRUE" *) reg  [1:0] dqm = 2'b00;

assign SDRAM_nCS  = chip;
assign SDRAM_nRAS = command[2];
assign SDRAM_nCAS = command[1];
assign SDRAM_nWE  = command[0];
assign SDRAM_CKE  = 1'b1;
assign {SDRAM_DQMH,SDRAM_DQML} = dqm;

// Registered DQ output with one output enable per pin (as in the MSX and PC Engine cores and
// MegaST's sdram_m65.v): a single enable register cannot be packed into 16 pads.
genvar dq_i;
generate
	for (dq_i = 0; dq_i < 16; dq_i = dq_i + 1) begin : g_dq
		assign SDRAM_DQ[dq_i] = dq_oe[dq_i] ? dq_out[dq_i] : 1'bz;
	end
endgenerate

// The read data: SDRAM_DQ itself (DQ_CLK = 0), or the pad register dq_pad on clk_dq (DQ_CLK = 1).
// data_reg takes it on every clk edge; the one 3 clk after the READ (q = 6) goes to dout.
wire [15:0] dq_in;
generate
	if (DQ_CLK) begin : g_dq_clk
		(* IOB = "TRUE" *) reg [15:0] dq_pad;
		always @(posedge clk_dq) dq_pad <= SDRAM_DQ;
		assign dq_in = dq_pad;
	end else begin : g_dq_pin
		assign dq_in = SDRAM_DQ;
	end
endgenerate

reg [15:0] data_reg;

// slot state
reg  [3:0] q = STATE_FREE;
reg        old_ref = 1'b0;
reg        old_rd = 1'b0;            // rd at the start of the slot before
reg  [9:0] rfsh_cnt = 10'd0;         // clk since the last AUTO REFRESH (stops at 1023)
reg        ready = 1'b0;             // the power-up sequence is done
reg [13:0] init_cnt = 14'd0;

// the request, taken at q = 0
reg        rq_req = 1'b0;            // the slot has an access
reg        rq_wr = 1'b0;             // a download byte (DQM masks the other byte)
reg [22:0] rq_a = 23'd0;
reg  [1:0] rq_bank = 2'd0;
reg  [7:0] rq_data = 8'd0;
reg        ack_val = 1'b0;           // the we of the download byte in the slot

wire ref_edge  = ~old_ref & clkref;
wire slot_open = q[3];               // q >= 8: the slot before is done

always @(posedge clk) begin
	old_ref <= clkref;
	if (rfsh_cnt != 10'h3FF) rfsh_cnt <= rfsh_cnt + 1'd1;

	command  <= CMD_NOP;
	dq_oe    <= 16'h0000;
	dqm      <= 2'b00;
	data_reg <= dq_in;

	if (!ready) begin
		// power-up sequence (requests wait: we_ack stays, dout stays FFh, rd_rdy stays high)
		init_cnt <= init_cnt + 1'd1;
		if (init_cnt == INIT_PRE - 14'd1) chip <= 1'b0;
		if (init_cnt == INIT_PRE) begin
			command <= CMD_PRECHARGE;
			SDRAM_A <= 13'b0010000000000;          // all banks
			SDRAM_BA <= 2'b00;
		end
		if (init_cnt > INIT_PRE && init_cnt <= INIT_PRE + 14'd64 && init_cnt[2:0] == 3'd0) begin
			command  <= CMD_AUTO_REFRESH;
			rfsh_cnt <= 10'd0;
		end
		if (init_cnt == INIT_LMR) begin
			command <= CMD_LOAD_MODE;
			SDRAM_A <= MODE;
		end
		if (init_cnt == INIT_DONE) ready <= 1'b1;
		q <= STATE_FREE;
	end
	else begin
		if (q != STATE_FREE) q <= q + 1'd1;
		if (ref_edge && slot_open) q <= STATE_IDLE;

		case (q)
			STATE_IDLE: begin
				rq_req <= 1'b0;
				rq_wr  <= 1'b0;
				old_rd <= rd;
				if (we_ack != we) begin               // download byte
					rq_req  <= 1'b1;
					rq_wr   <= 1'b1;
					{rq_bank, rq_a} <= waddr;
					rq_data <= din;
				end
				else if (~old_rd & rd) begin          // CPU read
					rq_req <= 1'b1;
					rd_rdy <= 1'b0;
					{rq_bank, rq_a} <= raddr;
				end
				ack_val <= we;
			end

			STATE_START: if (rq_req) begin
				command  <= CMD_ACTIVE;
				SDRAM_A  <= rq_a[21:9];
				SDRAM_BA <= rq_bank;
			end

			STATE_CONT: if (rq_req) begin
				// A12 / A11: the byte masks, as on MiSTer (no column bits); A10 = 0: no auto precharge
				SDRAM_A <= {~rq_a[0]&rq_wr, rq_a[0]&rq_wr, 2'b00, rq_a[22], rq_a[8:1]};
				dqm     <= {~rq_a[0]&rq_wr, rq_a[0]&rq_wr};
				if (rq_wr) begin
					command <= CMD_WRITE;
					dq_out  <= {rq_data, rq_data};
					dq_oe   <= 16'hFFFF;
				end
				else command <= CMD_READ;
			end

			STATE_PRE: if (rq_req) begin
				command <= CMD_PRECHARGE;             // the bank of the slot (BA kept, A10 = 0)
			end

			STATE_READY: begin
				if (rq_req) begin
					if (rq_wr) we_ack <= ack_val;
					else dout <= rq_a[0] ? data_reg[15:8] : data_reg[7:0];
				end
				rd_rdy <= 1'b1;
				if (rfsh_cnt >= RFSH_DUE) begin
					command  <= CMD_AUTO_REFRESH;
					rfsh_cnt <= 10'd0;
				end
			end

			default: ;
		endcase
	end

	if (init) begin
		ready    <= 1'b0;
		init_cnt <= 14'd0;
		chip     <= 1'b1;
		q        <= STATE_FREE;
		rq_req   <= 1'b0;
		rd_rdy   <= 1'b1;
	end
end

// synthesis translate_off
// simulation: a clkref edge that finds the slot before still running would be lost
integer ref_lost = 0;
always @(posedge clk) if (ready && !init && ref_edge && !slot_open) begin
	ref_lost = ref_lost + 1;
	$display("%t sdram: clkref edge at q = %0d lost", $time, q);
end
// synthesis translate_on

endmodule
