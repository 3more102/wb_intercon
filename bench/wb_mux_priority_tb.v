// SPDX-License-Identifier: ISC
// Directed checks of wb_mux's documented lowest-index address priority.
`timescale 1ns/1ps
`default_nettype none
module wb_mux_priority_case
  #(parameter N = 3,
    parameter [N*8-1:0] MATCH_ADDR = {8'h00, 8'h80, 8'ha0},
    parameter [N*8-1:0] MATCH_MASK = {8'h00, 8'hc0, 8'hf0})
   (output reg done);

   reg clk = 0, rst = 1;
   reg [7:0] adr;
   reg [31:0] wr_dat;
   reg [3:0] sel;
   reg we, cyc, stb;
   reg [2:0] cti;
   reg [1:0] bte;
   reg [N*32-1:0] rd_dat;
   reg [N-1:0] ack, err, rty;
   wire [N*8-1:0] dev_adr;
   wire [N*32-1:0] dev_dat;
   wire [N*4-1:0] dev_sel;
   wire [N-1:0] dev_we, dev_cyc, dev_stb;
   wire [N*3-1:0] dev_cti;
   wire [N*2-1:0] dev_bte;
   wire [31:0] host_dat;
   wire host_ack, host_err, host_rty;

   wb_mux #(.aw(8), .dw(32), .num_devices(N),
            .MATCH_ADDR(MATCH_ADDR), .MATCH_MASK(MATCH_MASK)) dut
     (.wb_clk_i(clk), .wb_rst_i(rst), .wbm_adr_i(adr),
      .wbm_dat_i(wr_dat), .wbm_sel_i(sel), .wbm_we_i(we),
      .wbm_cyc_i(cyc), .wbm_stb_i(stb), .wbm_cti_i(cti), .wbm_bte_i(bte),
      .wbm_dat_o(host_dat), .wbm_ack_o(host_ack), .wbm_err_o(host_err),
      .wbm_rty_o(host_rty),
      .wbs_adr_o(dev_adr), .wbs_dat_o(dev_dat), .wbs_sel_o(dev_sel),
      .wbs_we_o(dev_we), .wbs_cyc_o(dev_cyc), .wbs_stb_o(dev_stb),
      .wbs_cti_o(dev_cti), .wbs_bte_o(dev_bte),
      .wbs_dat_i(rd_dat), .wbs_ack_i(ack), .wbs_err_i(err), .wbs_rty_i(rty));

   // Independent interval oracle for each of the three specified maps.
   // This does not repeat the DUT's mask/first-one calculation.
   function integer destination;
      input integer addr;
      begin
         if (N == 1) destination = 0;
         else if (N == 3) begin
            if (addr >= 160 && addr < 176) destination = 0;
            else if (addr >= 128 && addr < 192) destination = 1;
            else destination = 2;
         end else begin
            if (addr == 165) destination = 0;
            else if (addr >= 160 && addr < 176) destination = 1;
            else if (addr >= 128 && addr < 192) destination = 2;
            else if (addr < 128) destination = 3;
            else destination = 4;
         end
      end
   endfunction

   integer a, response, i, chosen, scenarios, checks;
   reg [N-1:0] expected_cyc;

   initial begin
      done = 0;
      checks = 0;
      scenarios = 0;
      adr = 0;
      wr_dat = 0;
      sel = 0;
      we = 0; cyc = 0; stb = 0;
      cti = 0; bte = 0;
      rd_dat = 0;
      ack = 0; err = 0; rty = 0;
      #1 clk = 1;
      #1 clk = 0;
      rst = 0;

      for (a = 0; a < 256; a = a + 1) begin
         for (response = 0; response < 4; response = response + 1) begin
            chosen = destination(a);
            adr = a[7:0];
            wr_dat = 32'hc0000000 | (a << 8) | response;
            sel = a[3:0];
            we = a[0];
            cti = a[2:0];
            bte = a[5:4];
            cyc = 1;
            stb = 1;
            expected_cyc = 0;
            expected_cyc[chosen] = 1;

            for (i = 0; i < N; i = i + 1) begin
               rd_dat[i*32+:32] = 32'h51000000 | (i << 16) | a;
               // Deliberately drive unrelated return signals on inactive
               // ports as a mux-isolation check, not a protocol traffic model.
               ack[i] = (i == chosen) ? (response == 1) : (response != 1);
               err[i] = (i == chosen) ? (response == 2) : (response != 2);
               rty[i] = (i == chosen) ? (response == 3) : (response != 3);
            end
            #1 clk = 1;
            #1 clk = 0;
            #1;
            if (dev_cyc !== expected_cyc)
              $fatal(1, "N=%0d addr=%h expected CYC %b actual %b",
                     N, adr, expected_cyc, dev_cyc);
            checks = checks + 1;
            if (host_dat !== (32'h51000000 | (chosen << 16) | a))
              $fatal(1, "N=%0d addr=%h selected read data mismatch", N, adr);
            checks = checks + 1;
            if ({host_ack, host_err, host_rty} !==
                {(response == 1), (response == 2), (response == 3)})
              $fatal(1, "N=%0d addr=%h selected response mismatch", N, adr);
            checks = checks + 1;
            if ({dev_adr[chosen*8+:8], dev_dat[chosen*32+:32],
                 dev_sel[chosen*4+:4], dev_we[chosen], dev_stb[chosen],
                 dev_cti[chosen*3+:3], dev_bte[chosen*2+:2]}
                !== {adr, wr_dat, sel, we, stb, cti, bte})
              $fatal(1, "N=%0d addr=%h selected request mismatch", N, adr);
            checks = checks + 1;

            cyc = 0;
            stb = 0;
            #1;
            if (dev_cyc !== {N{1'b0}})
              $fatal(1, "N=%0d addr=%h inactive request asserted CYC", N, adr);
            checks = checks + 1;
            scenarios = scenarios + 1;
         end
      end
      if (scenarios != 1024 || checks != 5120)
        $fatal(1, "N=%0d unexpected scenario/check counts", N);
      $display("N=%0d: %0d address/response scenarios, %0d checks passed",
               N, scenarios, checks);
      done = 1;
   end
endmodule

module wb_mux_priority_tb;
   wire d1, d3, d5;
   wb_mux_priority_case #(.N(1), .MATCH_ADDR(8'h00), .MATCH_MASK(8'h00))
     one(d1);
   wb_mux_priority_case three(d3);
   wb_mux_priority_case #(.N(5),
      .MATCH_ADDR({8'h00,8'h00,8'h80,8'ha0,8'ha5}),
      .MATCH_MASK({8'h00,8'h80,8'hc0,8'hf0,8'hff})) five(d5);
   initial begin
      wait (d1 && d3 && d5);
      $display("All wb_mux priority scenarios passed");
      $finish;
   end
   initial begin
      #10000;
      $fatal(1, "wb_mux priority test timed out");
   end
endmodule
`default_nettype wire
