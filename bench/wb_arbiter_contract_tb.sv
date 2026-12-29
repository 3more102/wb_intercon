// SPDX-License-Identifier: ISC
// Directed interface coverage for wb_arbiter. The expected owner is computed
// from the external request mask and reset/release history, not DUT internals.
`timescale 1ns/1ps
`default_nettype none
module wb_arbiter_contract_case #(
  parameter integer N = 3,
  parameter integer AW = 32
) (input wire clk, output reg done);

  reg rst = 1;
  reg [N*AW-1:0] m_addr = 0;
  reg [N*32-1:0] m_data = 0;
  reg [N*4-1:0] m_sel = 0;
  reg [N-1:0] m_we = 0, m_cyc = 0, m_stb = 0;
  reg [N*3-1:0] m_cti = 0;
  reg [N*2-1:0] m_bte = 0;
  wire [N*32-1:0] m_rdata;
  wire [N-1:0] m_ack, m_err, m_rty;
  wire [AW-1:0] s_addr;
  wire [31:0] s_data;
  wire [3:0] s_sel;
  wire s_we, s_cyc, s_stb;
  wire [2:0] s_cti;
  wire [1:0] s_bte;
  reg [31:0] s_rdata = 0;
  reg s_ack = 0, s_err = 0, s_rty = 0;

  integer checks = 0, steps = 0;
  integer completions = 0, ack_count = 0, err_count = 0, rty_count = 0;
  integer gaps = 0, contended_gaps = 0, cases = 0;
  integer mask_id, variation, serial = 0;
  reg [N-1:0] seen_ack = 0, seen_err = 0, seen_rty = 0;

  wb_arbiter #(.dw(32), .aw(AW), .num_masters(N)) dut (
    .wb_clk_i(clk), .wb_rst_i(rst),
    .wbm_adr_i(m_addr), .wbm_dat_i(m_data), .wbm_sel_i(m_sel),
    .wbm_we_i(m_we), .wbm_cyc_i(m_cyc), .wbm_stb_i(m_stb),
    .wbm_cti_i(m_cti), .wbm_bte_i(m_bte),
    .wbm_dat_o(m_rdata), .wbm_ack_o(m_ack), .wbm_err_o(m_err),
    .wbm_rty_o(m_rty), .wbs_adr_o(s_addr), .wbs_dat_o(s_data),
    .wbs_sel_o(s_sel), .wbs_we_o(s_we), .wbs_cyc_o(s_cyc),
    .wbs_stb_o(s_stb), .wbs_cti_o(s_cti), .wbs_bte_o(s_bte),
    .wbs_dat_i(s_rdata), .wbs_ack_i(s_ack), .wbs_err_i(s_err),
    .wbs_rty_i(s_rty)
  );

  function automatic [AW-1:0] addr_for(input integer p, tag, beat);
    addr_for = AW'(64'h123456789abc0000 ^ (64'(tag) << 8) ^
                   (64'(p) << 4) ^ (64'(beat) << 2));
  endfunction
  function automatic [31:0] data_for(input integer p, tag, beat);
    data_for = 32'hdb123456 ^ (tag * 32'h9e3779b9) ^
               ((p + 1) * 32'h01010101) ^ (beat * 32'h01000000);
  endfunction
  function automatic [3:0] sel_for(input integer p, tag, beat);
    sel_for = 4'((tag + p + beat) % 15 + 1);
  endfunction
  function automatic bit we_for(input integer p, tag);
    we_for = 1'((tag + p) % 2);
  endfunction
  function automatic [1:0] bte_for(input integer p, tag);
    bte_for = 2'((tag + p) % 4);
  endfunction

  task automatic check(input bit ok, input string reason);
    checks++;
    if (!ok)
      $fatal(1, "wb arbiter N=%0d AW=%0d case=%0d step=%0d: %s",
             N, AW, cases, steps, reason);
  endtask

  task automatic drive_packet(input integer p, tag, beat);
    m_addr[p*AW+:AW] = addr_for(p, tag, beat);
    m_data[p*32+:32] = data_for(p, tag, beat);
    m_sel[p*4+:4] = sel_for(p, tag, beat);
    m_we[p] = we_for(p, tag);
    m_cti[p*3+:3] = (beat == 0) ? 3'b010 : 3'b111;
    m_bte[p*2+:2] = bte_for(p, tag);
  endtask

  task automatic no_response();
    check({m_ack, m_err, m_rty} === '0, "unexpected termination");
    check(m_rdata === {N{s_rdata}}, "return data broadcast");
  endtask

  // Allow the arbiter its documented one/two-cycle handoff latency. There
  // must be no visible cycle belonging to a different waiting host.
  task automatic wait_owner(input integer p, tag);
    integer waited;
    bit saw;
    waited = 0;
    saw = 0;
    while (waited < 3 && !saw) begin
      @(posedge clk);
      #1;
      waited++;
      no_response();
      if (s_cyc === 1'b1) begin
        check(s_addr === addr_for(p, tag, 0), "grant/order after handoff");
        saw = 1;
      end
    end
    check(waited < 3, "handoff exceeded two clock cycles");
    check(s_cyc === 1'b1, "missing selected cycle");
  endtask

  // The owner retains CYC across the first acknowledged burst beat and a
  // strobe gap; all other hosts remain waiting with different lane values.
  // The second beat terminates using exactly one of ACK, ERR or RTY.
  task automatic step(input integer p, tag, beat, input bit stb,
                      input integer termination);
    reg [N-1:0] owner_mask;
    @(negedge clk);
    steps++;
    owner_mask = '0;
    owner_mask[p] = 1;
    drive_packet(p, tag, beat);
    m_stb[p] = stb;
    s_ack = termination == 1;
    s_err = termination == 2;
    s_rty = termination == 3;
    s_rdata = 32'h8ea90000 ^ (tag * 257 + p * 31 + beat * 7 + steps);
    #1;
    check(s_cyc === 1'b1, "owner must retain cycle while waiting");
    check(s_stb === stb, "selected strobe, not waiting-host strobe");
    check(s_addr === addr_for(p, tag, beat), "selected address");
    check(s_data === data_for(p, tag, beat), "selected write data");
    check(s_sel === sel_for(p, tag, beat), "selected byte lanes");
    check(s_we === we_for(p, tag), "selected write enable");
    check(s_cti === ((beat == 0) ? 3'b010 : 3'b111), "selected cycle type");
    check(s_bte === bte_for(p, tag), "selected burst type");
    check(m_rdata === {N{s_rdata}}, "read data broadcast");
    check(m_ack === (s_ack ? owner_mask : '0), "ACK only to owning host");
    check(m_err === (s_err ? owner_mask : '0), "ERR only to owning host");
    check(m_rty === (s_rty ? owner_mask : '0), "RTY only to owning host");

    if (!stb) begin
      gaps++;
      if ((m_cyc & ~owner_mask) != 0) contended_gaps++;
    end
    case (termination)
      1: begin ack_count++; seen_ack[p] = 1; end
      2: begin err_count++; seen_err[p] = 1; end
      3: begin rty_count++; seen_rty[p] = 1; end
      default: ;
    endcase
    if (termination != 0) completions++;
    if ($test$plusargs("trace")) begin
      $display("TRACE %0d %0d %0d %0d %0d %0d %0h %0h %0b %0b %0h %0h %0h %0h %0b %0b %0h %0h %0h %0h %0h %0h",
               N, AW, cases, steps, tag, beat, m_cyc, m_stb, s_cyc, s_stb,
               s_addr, s_data, s_sel, s_rdata, s_we, {s_ack,s_err,s_rty},
               m_ack, m_err, m_rty, s_cti, s_bte, m_rdata);
    end
    @(posedge clk);
  endtask

  task automatic run_case(
      input reg [N-1:0] mask, input integer tag, start, variation,
      input bit do_reset);
    integer p, n;
    cases++;
    @(negedge clk);
    m_cyc = '0;
    m_stb = '0;
    s_ack = 0; s_err = 0; s_rty = 0;
    if (do_reset) begin
      rst = 1;
      repeat (2) @(posedge clk);
      @(negedge clk);
      rst = 0;
    end
    for (n=0; n<N; n++) drive_packet(n, tag, 0);
    m_cyc = mask;
    m_stb = mask;
    for (n=0; n<N; n++) begin
      p = (start + n) % N;
      if (mask[p]) begin
        wait_owner(p, tag);
        step(p, tag, 0, 1, 0);
        step(p, tag, 0, 1, 1);
        step(p, tag, 1, 0, 0);
        step(p, tag, 1, 1, 0);
        step(p, tag, 1, 1, variation + 1);
        @(negedge clk);
        m_cyc[p] = 0;
        m_stb[p] = 0;
        s_ack = 0; s_err = 0; s_rty = 0;
      end
    end
    @(posedge clk);
    #1;
    check(s_cyc === 1'b0, "cycle idle after final owner release");
    no_response();
  endtask

  initial begin
    done = 0;
    for (mask_id=1; mask_id<(1<<N); mask_id++) begin
      for (variation=0; variation<3; variation++) begin
        run_case(N'(mask_id), serial, 0, variation, 1);
        serial++;
      end
    end
    // The previous owner was N-1. Skip reset, acquire N-1 first and
    // verify the subsequent circular handoff wraps through port zero.
    run_case('1, serial, N-1, 2, 0);
    check(seen_ack === '1 && seen_err === '1 && seen_rty === '1,
          "each host must receive each termination");
    check(completions == ack_count + err_count + rty_count,
          "termination accounting");
    check(steps == gaps * 5 && completions == gaps * 2, "beat accounting");
    $display("wb_arbiter N=%0d AW=%0d cases=%0d steps=%0d checks=%0d completions=%0d ack=%0d err=%0d rty=%0d gaps=%0d contended=%0d",
             N, AW, cases, steps, checks, completions, ack_count,
             err_count, rty_count, gaps, contended_gaps);
    done = 1;
  end
endmodule

module wb_arbiter_contract_tb;
  reg clk = 0;
  always #5 clk = ~clk;
  wire [4:0] done;
  wb_arbiter_contract_case #(.N(1),.AW(32)) c1(clk,done[0]);
  wb_arbiter_contract_case #(.N(2),.AW(17)) c2(clk,done[1]);
  wb_arbiter_contract_case #(.N(3),.AW(32)) c3(clk,done[2]);
  wb_arbiter_contract_case #(.N(5),.AW(37)) c4(clk,done[3]);
  wb_arbiter_contract_case #(.N(8),.AW(32)) c5(clk,done[4]);
  initial begin
    wait (&done);
    $display("wb_arbiter_contract_tb PASS");
    $finish;
  end
  initial begin
    #1000000;
    $fatal(1, "wb_arbiter_contract_tb timeout");
  end
endmodule
`default_nettype wire
